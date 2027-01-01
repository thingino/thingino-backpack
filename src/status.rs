//! Being findable the way a thingino camera is: an mDNS announcement of `_thingino._tcp`,
//! which the thingino app browses (its instance name is taken for the hostname, as a
//! camera's mdnsd publishes it), and a page on port 80, which the app's hub opens when the
//! entry is tapped. The page is static: it says how to reach the dfu-remote daemon, the
//! console and the flash programmer, draws the wiring, and drives the camera, all through
//! the API below.
//!
//! * `GET /api/info`: the unit's name, chip, firmware version, uptime, ports, addresses and
//!   the GPIOs in use, as JSON.
//! * `POST /api/spi`: serprog commands for the flash programmer, from a browser (see
//!   [`crate::spi_http`]).
//! * `GET /api/log`: the unit's own recent log, as text.
//! * `GET /api/bootlog`: the camera's boot log, from its last power-on (see
//!   [`crate::bootlog`]); `?download` as a file. `?id=<id>&from=<byte>` is the page's live
//!   view: the bytes it has not seen, up to 32 KB, with the capture's id and where they start
//!   in `X-Bootlog-Id` and `X-Bootlog-From`. `GET /api/camera` reports it as `bootlog`, and
//!   how long one runs as `bootlog_s`, which `POST /api/camera?bootlog_s=` sets (5, 10, 30,
//!   60 or 120). With PSRAM the captures before the last are kept too, listed there as
//!   `past`; `?boot=<id>` is one of them.
//! * `POST /api/board?board=<name>`: the board the Wiring tab draws, kept on the unit;
//!   `/api/info` has it, or a guess from the chip until one is set.
//! * `GET /api/uarts`: each UART's on, name, baud rate, RX pull, whether TX
//!   drives with the camera off (`tx_always`), pins and TCP port, as JSON.
//! * `POST /api/uarts?uart=<0 to 2>&on=0|1`, `&name=<name>`, `&baud=<rate>`,
//!   `&pull=down|up|off` or `&tx_always=0|1`: turns UART 2 or 3 on or off (a restart), names a
//!   UART, or sets its baud rate, the pull on its RX or whether TX drives with the camera off,
//!   now and on every boot after.
//! * `GET /api/camera`: power, boot pin, USB devices enumerated and their VID:PID, how
//!   long a USB transfer has gone unanswered, power cycles done for recovery, BOOTSEL's
//!   sense, how many clients each UART's console has (`console`), and what the dfu-remote
//!   daemon is doing to the camera and for how many seconds (`dfu`, `dfu_s`), as JSON.
//! * `POST /api/camera?action=<action>`: one of [`Action::NAMES`]; answers
//!   `{"ok":true,"message":...}` or `{"ok":false,"error":...}`.
//! * `POST /api/camera?power_start=on`, `off` or `last`: the camera's power when the backpack
//!   powers up; `last` is as Power on or Power off last left it.
//! * `POST /api/camera?startup=bootrom` or `normal`: whether the camera enters its bootrom
//!   at every start of the backpack, as the bootrom action does. Same answers.
//! * `POST /api/camera?bootsel=low` or `high`: what BOOTSEL does to boot from USB, now and
//!   on every boot after. Same answers.
//! * `POST /api/camera?usb_port=on` or `off`: whether the backpack holds the camera's USB
//!   lines, now and on every boot after (see [`crate::usb`]). Same answers.
//! * `POST /api/camera?usb_adapter=on` or `off`, on the S2 and S3: the camera's USB port as
//!   an ASIX USB Ethernet adapter bridged onto Wi-Fi (components/asixdev) instead of the USB
//!   host and the dfu-remote daemon, saved and applied by a restart that keeps the camera's
//!   power. `GET /api/camera` reports it (`usb_adapter`). Same answers.
//! * `GET /api/flash`: whether the flash programmer drives the chip's VCC and HOLD, as JSON.
//! * `POST /api/flash?vcc=driven|alone|off&hold=driven|alone`, either or both: what it drives
//!   from the next flashrom session on, and on every boot after. Same answers.
//! * `GET /api/drive`: the drive strength of each pin the unit drives, as JSON.
//! * `POST /api/drive?<line>=0..3`, one or more lines, `default` for a line's own: sets it
//!   now and on every boot after. Same answers.
//! * `GET /api/wifi`, on the Wi-Fi builds: the radio's TX power cap in dBm, whether this boot
//!   followed a brownout, which holds it at 13 dBm until the next reset, and the network's
//!   signal strength, SSID and channel, as JSON.
//! * `POST /api/wifi?tx_dbm=<dBm>`, on the Wi-Fi builds: caps the TX power, 2 to 20 dBm, now
//!   and on every boot after. Same answers as the camera's.
//! * `POST /api/wifi?antenna=onboard` or `external`, on boards with an RF switch (the XIAO
//!   ESP32C6, the ESP32-C5-Zero): the antenna, now and on every boot after. `GET /api/wifi`
//!   reports it (`antenna`, null without a switch). Same answers.
//! * `POST /api/wifi-change`, on the Wi-Fi builds, a form body `ssid=<name>&pass=<passphrase>`:
//!   restarts to join that network, and goes back to the one in use if it gives no address
//!   within 45 s (see [`crate::wifi`]). Same answers.
//! * `POST /api/wifi-reset`, on the Wi-Fi builds: forgets the network, the hostname and the
//!   TX power, and restarts into the setup portal. Same answers.
//! * `POST /api/restart`: restarts the backpack, the camera's power left as it is. Same
//!   answers.
//! * `GET /api/ota`: the running firmware's version, its OTA slot and whether it is confirmed.
//! * `POST /api/ota`, a release's app image as the body: writes it to the slot not running
//!   and restarts into it (see [`crate::ota`]). Same answers. `GET` also has the
//!   bootloader's version.
//! * `POST /api/ota?part=bootloader`, a release's bootloader image as the body: stages and
//!   verifies it, then copies it over the bootloader; no restart. A power cut during the
//!   copy leaves a unit that starts only after a flash over USB.

use core::ffi::CStr;
use std::net::{Ipv4Addr, Ipv6Addr};
use std::sync::Arc;

use esp_idf_svc::http::server::{Configuration, EspHttpConnection, EspHttpServer, Request};
use esp_idf_svc::http::Method;
use esp_idf_svc::io::{EspIOError, Write};
use esp_idf_svc::mdns::EspMdns;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys;

use crate::camera::{self, Action, Camera};
use crate::console;
use crate::drive;
use crate::ota;
use crate::serprog;

/// What the page changes on the Wi-Fi builds. The closures answer what to tell the user.
pub struct Wifi {
    /// Restarts to join another network, on trial: the one in use comes back if it fails.
    pub change: Box<dyn Fn(&str, &str) -> Result<String, String> + Send + Sync + 'static>,
    /// Forgets the network, the hostname and the TX power, and restarts into the setup
    /// portal.
    pub reset: Box<dyn Fn() -> Result<String, String> + Send + Sync + 'static>,
    /// Caps the radio's TX power, in quarter-dBm, now and on every boot after.
    pub set_tx_power: Box<dyn Fn(i8) -> Result<String, String> + Send + Sync + 'static>,
    /// The radio's TX power cap now, in quarter-dBm.
    pub tx_power: fn() -> Option<i8>,
    /// This boot followed a brownout, which holds the radio at 13 dBm until the next reset.
    pub browned_out: bool,
    /// The network joined: signal strength in dBm, SSID and channel.
    pub link: fn() -> Option<(i8, String, u8)>,
    /// The antenna in use (true: external), on a board with an RF switch.
    pub antenna: fn() -> Option<bool>,
    /// Switches the antenna, now and on every boot after.
    pub set_antenna: Box<dyn Fn(bool) -> Result<String, String> + Send + Sync + 'static>,
}

/// The announcement and the page; dropping it ends both.
pub struct Status {
    _mdns: EspMdns,
    _server: EspHttpServer<'static>,
}

pub fn start(hostname: &str, camera: Arc<Camera>, wifi: Option<Wifi>, nvs: EspDefaultNvsPartition) -> Result<Status, String> {
    let _ = NVS.set(nvs);
    let mut mdns = EspMdns::take().map_err(|err| format!("mDNS: {err}"))?;
    mdns.set_hostname(hostname).map_err(|err| format!("mDNS: {err}"))?;
    mdns.set_instance_name(hostname).map_err(|err| format!("mDNS: {err}"))?;
    mdns.add_service(Some(hostname), "_thingino", "_tcp", 80, &[])
        .map_err(|err| format!("mDNS: {err}"))?;

    // A browser opens up to six connections to the unit, and its terminals a WebSocket
    // each. When all are taken, the server closes the least recently used to make room,
    // and a terminal only being read from would be that one: room for two tabs, out of
    // lwIP's budget (sdkconfig.defaults). The handlers format onto the heap; a firmware
    // update's write and verify left 0.7 KB of 4 KB unused, but /api/spi, a loopback
    // serprog session inside a handler, overflowed 5 KB, so 8 KB.
    let mut server = EspHttpServer::new(&Configuration {
        max_open_sockets: 14,
        stack_size: 8192,
        ..Default::default()
    })
    .map_err(|err| format!("status page: {err}"))?;
    let name = hostname.to_owned();
    let pins = camera.pins();
    let has_wifi = wifi.is_some();
    server
        .fn_handler("/", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            let headers = [("Content-Type", "text/html; charset=utf-8"), ("Content-Encoding", "gzip"), ("Cache-Control", "no-store")];
            req.into_response(200, None, &headers)?.write_all(PAGE)
        })
        .map_err(|err| format!("status page: {err}"))?;
    for (path, font) in FONTS {
        server
            .fn_handler(path, Method::Get, move |req: Request<&mut EspHttpConnection<'_>>| {
                req.into_response(200, None, &[("Content-Type", "font/woff2"), ("Cache-Control", "max-age=31536000, immutable")])?
                    .write_all(font)
            })
            .map_err(|err| format!("status page: {err}"))?;
    }
    crate::terminal::register(&mut server).map_err(|err| format!("status page: {err}"))?;
    crate::spi_http::register(&mut server).map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/log", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            req.into_response(200, None, &[("Content-Type", "text/plain; charset=utf-8"), ("Cache-Control", "no-store")])?
                .write_all(crate::logbuf::text().as_bytes())
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/bootlog", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query).to_owned();
            let field = |name: &str| query.split('&').find_map(|pair| pair.strip_prefix(name));
            // One of the captures before the last, by its id.
            let boot = field("boot=").map(|id| id.parse::<u32>().unwrap_or(0));
            let Some((id, summary)) = crate::bootlog::summary(boot) else {
                return req
                    .into_response(404, None, &[("Content-Type", "text/plain; charset=utf-8")])?
                    .write_all(if boot.is_some() {
                        b"that boot log is gone\n".as_slice()
                    } else {
                        b"no boot log yet: one is recorded when the camera powers on\n".as_slice()
                    });
            };
            // The live view: what it has not seen of capture `id`, from byte `from`, up to
            // 8 KB a request, 32 KB with PSRAM; a new capture starts again at 0. The headers
            // say which.
            if let (None, Some(seen), Some(from)) = (boot, field("id="), field("from=")) {
                let (seen, from) = (seen.parse().unwrap_or(0), from.parse().unwrap_or(0));
                let mut pieces = Vec::new();
                let (mut id, mut start, mut at) = (seen, from, from);
                let most = if crate::bootlog::in_psram() { 32 * 1024 } else { 8 * 1024 };
                while pieces.len() < most {
                    let Some((now, piece_at, piece)) = crate::bootlog::since(id, at) else { break };
                    if now != id {
                        (id, start) = (now, 0);
                        pieces.clear();
                    }
                    if piece.is_empty() {
                        break;
                    }
                    if pieces.try_reserve(piece.len()).is_err() {
                        break;
                    }
                    at = piece_at + piece.len();
                    pieces.extend_from_slice(&piece);
                }
                let (id, start) = (id.to_string(), start.to_string());
                return req
                    .into_response(
                        200,
                        None,
                        &[
                            ("Content-Type", "application/octet-stream"),
                            ("Cache-Control", "no-store"),
                            ("X-Bootlog-Id", &id),
                            ("X-Bootlog-From", &start),
                        ],
                    )?
                    .write_all(&pieces);
            }
            let mut headers = vec![("Content-Type", "text/plain; charset=utf-8"), ("Cache-Control", "no-store")];
            if query.split('&').any(|pair| pair == "download") {
                headers.push(("Content-Disposition", "attachment; filename=\"bootlog.txt\""));
            }
            let mut response = req.into_response(200, None, &headers)?;
            response.write_all(summary.as_bytes())?;
            response.write_all(b"\n")?;
            // A piece at a time: the whole log at once could be a block the heap does not have.
            let mut at = 0;
            while let Some(piece) = crate::bootlog::piece_of(id, at).filter(|piece| !piece.is_empty()) {
                response.write_all(&piece)?;
                at += piece.len();
            }
            Ok(())
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/board", Method::Post, |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query);
            let board = crate::pairs(query).into_iter().find(|(key, _)| key == "board").map(|(_, board)| board);
            match board.ok_or_else(|| "give board=<name>".to_owned()).and_then(|board| set_board(&board)) {
                Ok(message) => json(req, &answer(Ok(message))),
                Err(error) => req
                    .into_response(400, None, &[("Content-Type", "application/json")])?
                    .write_all(answer(Err(error)).as_bytes()),
            }
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/info", Method::Get, move |req: Request<&mut EspHttpConnection<'_>>| {
            json(req, &info_json(&name, pins, has_wifi))
        })
        .map_err(|err| format!("status page: {err}"))?;
    if let Some(Wifi {
        change,
        reset,
        set_tx_power,
        tx_power,
        browned_out,
        link,
        antenna,
        set_antenna,
    }) = wifi
    {
        server
            .fn_handler("/api/wifi-change", Method::Post, move |mut req: Request<&mut EspHttpConnection<'_>>| {
                let mut body = [0u8; 512];
                let mut len = 0;
                while len < body.len() {
                    match req.read(&mut body[len..]) {
                        Ok(0) => break,
                        Ok(n) => len += n,
                        Err(err) => return json(req, &answer(Err(format!("reading the form: {err:?}")))),
                    }
                }
                let form = crate::pairs(&String::from_utf8_lossy(&body[..len]));
                let field = |key: &str| form.iter().find(|(name, _)| name == key).map_or("", |(_, value)| value.as_str());
                json(req, &answer(change(field("ssid"), field("pass"))))
            })
            .map_err(|err| format!("status page: {err}"))?;
        server
            .fn_handler("/api/wifi-reset", Method::Post, move |req: Request<&mut EspHttpConnection<'_>>| {
                json(req, &answer(reset()))
            })
            .map_err(|err| format!("status page: {err}"))?;
        server
            .fn_handler("/api/wifi", Method::Get, move |req: Request<&mut EspHttpConnection<'_>>| {
                let power = tx_power().map_or_else(|| "null".to_owned(), |power| (f32::from(power) / 4.0).to_string());
                let link = link().map_or_else(
                    || r#""rssi":null,"ssid":null,"channel":null"#.to_owned(),
                    |(rssi, ssid, channel)| format!(r#""rssi":{rssi},"ssid":"{}","channel":{channel}"#, json_escape(&ssid)),
                );
                let antenna = antenna().map_or("null", |external| if external { r#""external""# } else { r#""onboard""# });
                json(req, &format!(r#"{{"tx_dbm":{power},"brownout":{browned_out},{link},"antenna":{antenna}}}"#))
            })
            .map_err(|err| format!("status page: {err}"))?;
        server
            .fn_handler("/api/wifi", Method::Post, move |req: Request<&mut EspHttpConnection<'_>>| {
                let antenna = req.uri().split_once('?').and_then(|(_, query)| {
                    query.split('&').find_map(|pair| pair.strip_prefix("antenna=")).map(str::to_owned)
                });
                if let Some(antenna) = antenna {
                    let result = match antenna.as_str() {
                        "onboard" => set_antenna(false),
                        "external" => set_antenna(true),
                        _ => Err("antenna must be onboard or external".into()),
                    };
                    return json(req, &answer(result));
                }
                let power = req.uri().split_once('?').and_then(|(_, query)| {
                    query.split('&').find_map(|pair| pair.strip_prefix("tx_dbm=")).and_then(quarter_dbm)
                });
                let Some(power) = power else {
                    let body = r#"{"ok":false,"error":"tx_dbm must be the TX power in dBm, 2 to 20"}"#;
                    return req
                        .into_response(400, None, &[("Content-Type", "application/json")])?
                        .write_all(body.as_bytes());
                };
                json(req, &answer(set_tx_power(power)))
            })
            .map_err(|err| format!("status page: {err}"))?;
    }
    server
        .fn_handler("/api/ota", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            let running = ota::running();
            let body = format!(
                r#"{{"version":"{}","slot":"{}","state":"{}","bootloader":{}}}"#,
                json_escape(&build_id()),
                json_escape(&running.slot),
                running.state.name(),
                ota::bootloader_version().map_or_else(|| "null".to_owned(), |version| version.to_string())
            );
            json(req, &body)
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/ota", Method::Post, |mut req: Request<&mut EspHttpConnection<'_>>| {
            let len = req.connection().header("Content-Length").and_then(|len| len.trim().parse::<usize>().ok());
            let len = len.filter(|&len| len > 0);
            let Some(len) = len else {
                let body = r#"{"ok":false,"error":"send the image as the body, with its length"}"#;
                return req
                    .into_response(411, None, &[("Content-Type", "application/json")])?
                    .write_all(body.as_bytes());
            };
            let bootloader = req.uri().split_once('?').is_some_and(|(_, query)| query.split('&').any(|pair| pair == "part=bootloader"));
            let part = if bootloader { ota::Part::Bootloader } else { ota::Part::App };
            let result = ota::update(&mut req, len, part);
            json(req, &answer(result))
        })
        .map_err(|err| format!("status page: {err}"))?;
    let restarting = Arc::clone(&camera);
    server
        .fn_handler("/api/restart", Method::Post, move |req: Request<&mut EspHttpConnection<'_>>| {
            restarting.restart();
            json(req, &answer(Ok("Restarting; the camera keeps its power".to_owned())))
        })
        .map_err(|err| format!("status page: {err}"))?;
    let watched = Arc::clone(&camera);
    server
        .fn_handler("/api/camera", Method::Get, move |req: Request<&mut EspHttpConnection<'_>>| {
            json(req, &camera_json(&watched.status()))
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/camera", Method::Post, move |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query);
            let field = |name: &str| query.split('&').find_map(|pair| pair.strip_prefix(name));
            if let Some(adapter) = field("usb_adapter=") {
                let result = match adapter {
                    "on" => camera.set_adapter(true),
                    "off" => camera.set_adapter(false),
                    _ => Err("usb_adapter must be on or off".into()),
                };
                return json(req, &answer(result));
            }
            if let Some(port) = field("usb_port=") {
                let result = match port {
                    "on" => camera.set_usb(true),
                    "off" => camera.set_usb(false),
                    _ => Err("usb_port must be on or off".into()),
                };
                return json(req, &answer(result));
            }
            if let Some(mode) = field("power_start=") {
                let result = camera.set_power_start(mode);
                return json(req, &answer(result));
            }
            if let Some(startup) = field("startup=") {
                let result = match startup {
                    "bootrom" => camera.set_bootrom_at_start(true),
                    "normal" => camera.set_bootrom_at_start(false),
                    _ => Err("startup must be bootrom or normal".into()),
                };
                return json(req, &answer(result));
            }
            if let Some(seconds) = field("bootlog_s=") {
                let result = seconds.parse().map_err(|_| "bootlog_s must be a number".to_owned()).and_then(crate::bootlog::set_window);
                return json(req, &answer(result));
            }
            if let Some(level) = field("bootsel=") {
                let result = match level {
                    "low" => camera.set_bootsel(false),
                    "high" => camera.set_bootsel(true),
                    _ => Err("bootsel must be low or high".into()),
                };
                return json(req, &answer(result));
            }
            let Some(action) = field("action=").and_then(Action::parse) else {
                let body = format!(r#"{{"ok":false,"error":"action must be {}"}}"#, Action::NAMES);
                return req
                    .into_response(400, None, &[("Content-Type", "application/json")])?
                    .write_all(body.as_bytes());
            };
            json(req, &answer(camera.request(action)))
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/uarts", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            json(req, &console::json())
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/uarts", Method::Post, |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query);
            let fields = crate::pairs(query);
            let field = |name: &str| fields.iter().find(|(key, _)| key == name).map(|(_, value)| value.as_str());
            let line = field("uart").and_then(|line| line.parse::<usize>().ok());
            let result = match line {
                None => Err("uart must be a number from 0".into()),
                Some(line) => {
                    if let Some(on) = field("on") {
                        console::set_on(line, on == "1")
                    } else if let Some(name) = field("name") {
                        console::set_name(line, name)
                    } else if let Some(baud) = field("baud") {
                        baud.parse()
                            .map_err(|_| "baud must be a number".to_owned())
                            .and_then(|baud| console::set_baud(line, baud))
                    } else if let Some(pull) = field("pull") {
                        console::Pull::parse(pull)
                            .ok_or_else(|| "pull must be down, up or off".to_owned())
                            .and_then(|pull| console::set_pull(line, pull))
                    } else {
                        match field("tx_always") {
                            Some("1") => console::set_tx_always(line, true),
                            Some("0") => console::set_tx_always(line, false),
                            _ => Err("give on=0|1, name=<name>, baud=<rate>, pull=down|up|off or tx_always=0|1".into()),
                        }
                    }
                }
            };
            match result {
                Ok(message) => json(req, &answer(Ok(message))),
                Err(error) => req
                    .into_response(400, None, &[("Content-Type", "application/json")])?
                    .write_all(answer(Err(error)).as_bytes()),
            }
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/drive", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| json(req, &drive::json()))
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/drive", Method::Post, |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query);
            let result = drive::set(query);
            json(req, &answer(result))
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/flash", Method::Get, |req: Request<&mut EspHttpConnection<'_>>| {
            json(req, &flash_json(serprog::driven()))
        })
        .map_err(|err| format!("status page: {err}"))?;
    server
        .fn_handler("/api/flash", Method::Post, |req: Request<&mut EspHttpConnection<'_>>| {
            let query = req.uri().split_once('?').map_or("", |(_, query)| query);
            let field = |name: &str| query.split('&').find_map(|pair| pair.strip_prefix(name));
            let vcc = field("vcc=").map_or(Some(None), |value| serprog::Vcc::parse(value).map(Some));
            let hold = match field("hold=") {
                None => Some(None),
                Some("driven") => Some(Some(true)),
                Some("alone") => Some(Some(false)),
                Some(_) => None,
            };
            let (Some(vcc), Some(hold)) = (vcc, hold) else {
                let body = r#"{"ok":false,"error":"vcc must be driven, alone or off, and hold driven or alone"}"#;
                return req
                    .into_response(400, None, &[("Content-Type", "application/json")])?
                    .write_all(body.as_bytes());
            };
            if vcc.is_none() && hold.is_none() {
                let body = r#"{"ok":false,"error":"give vcc=driven|alone|off, hold=driven|alone or both"}"#;
                return req
                    .into_response(400, None, &[("Content-Type", "application/json")])?
                    .write_all(body.as_bytes());
            }
            json(req, &answer(serprog::set_driven(vcc, hold)))
        })
        .map_err(|err| format!("status page: {err}"))?;
    Ok(Status {
        _mdns: mdns,
        _server: server,
    })
}

/// The firmware version ESP-IDF stamped into the image: the project's `git describe`.
pub fn build_id() -> String {
    let desc = unsafe { &*sys::esp_app_get_description() };
    unsafe { CStr::from_ptr(desc.version.as_ptr()) }.to_string_lossy().into_owned()
}

/// The unit's addresses as clients write them with the daemon's port: IPv6 first, as the
/// network prefers it, bracketed.
pub(crate) fn endpoints() -> Vec<String> {
    let netif = unsafe { sys::esp_netif_get_handle_from_ifkey(crate::NETIF_KEY.as_ptr()) };
    if netif.is_null() {
        return Vec::new();
    }
    let mut out = Vec::new();
    let mut ip6: [sys::esp_ip6_addr_t; 4] = unsafe { core::mem::zeroed() };
    let count = unsafe { sys::esp_netif_get_all_ip6(netif, ip6.as_mut_ptr()) };
    for addr in &ip6[..usize::try_from(count).unwrap_or(0).min(ip6.len())] {
        let mut octets = [0u8; 16];
        for (chunk, word) in octets.chunks_exact_mut(4).zip(addr.addr) {
            chunk.copy_from_slice(&word.to_ne_bytes());
        }
        let ip = Ipv6Addr::from(octets);
        // A link-local address needs a zone the page cannot know.
        if !ip.is_unicast_link_local() {
            out.push(with_port(format!("[{ip}]")));
        }
    }
    let mut ip4: sys::esp_netif_ip_info_t = unsafe { core::mem::zeroed() };
    if unsafe { sys::esp_netif_get_ip_info(netif, &mut ip4) } == 0 && ip4.ip.addr != 0 {
        out.push(with_port(Ipv4Addr::from(ip4.ip.addr.to_ne_bytes()).to_string()));
    }
    out
}

/// An address with the dfu-remote port, where the build has the daemon.
fn with_port(address: String) -> String {
    match crate::dfu_port() {
        Some(port) => format!("{address}:{port}"),
        None => address,
    }
}

/// The page, `status.html` gzipped by the build: static, as everything that varies comes
/// from `/api/info` and the others.
const PAGE: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/status.html.gz"));

/// The thingino apps' typeface, the two weights the page uses: Montserrat, latin subset, under
/// the SIL Open Font License (`fonts/OFL.txt`).
const FONTS: [(&str, &[u8]); 2] = [
    ("/montserrat-400.woff2", include_bytes!("fonts/montserrat-400.woff2")),
    ("/montserrat-600.woff2", include_bytes!("fonts/montserrat-600.woff2")),
];

/// The unit's facts for the page: its names, ports and addresses, and the GPIOs in use.
/// `camera` is the power, boot pin and BOOTSEL GPIOs.
fn info_json(hostname: &str, camera: (i32, i32, i32), wifi: bool) -> String {
    let (tx, rx) = console::pins();
    let dfu = crate::dfu_port().map_or_else(|| "null".to_owned(), |port| port.to_string());
    let endpoints = endpoints().iter().map(|at| format!(r#""{}""#, json_escape(at))).collect::<Vec<_>>().join(",");
    let clip = serprog::pins().map_or_else(
        || "null".to_owned(),
        |clip| {
            format!(
                r#"{{"cs":{},"miso":{},"clk":{},"mosi":{},"vcc":{},"hold":{}}}"#,
                clip.cs, clip.miso, clip.clk, clip.mosi, clip.vcc, clip.hold
            )
        },
    );
    format!(
        r#"{{"name":"{}","chip":"{}","board":"{}","version":"{}","reset":"{}","panic":{},"temp_c":{},"uptime_s":{},"psram":{{"chip_mb":{},"used":{}}},"wifi":{wifi},"ports":{{"dfu":{dfu},"console":{},"rfc2217":{},"serprog":{}}},"endpoints":[{endpoints}],"pins":{{"power":{},"boot":{},"bootsel":{},"tx":{tx},"rx":{rx},{USB_PINS},"clip":{clip}}}}}"#,
        json_escape(hostname),
        json_escape(&chip()),
        json_escape(&board()),
        json_escape(&build_id()),
        reset_reason(),
        crate::crash::last().map_or_else(|| "null".to_owned(), |text| format!(r#""{}""#, json_escape(&text))),
        temperature().map_or_else(|| "null".to_owned(), |c| format!("{c:.1}")),
        // SAFETY: a plain read of the time since the chip started.
        unsafe { sys::esp_timer_get_time() } / 1_000_000,
        chip_psram_mb().map_or_else(|| "null".to_owned(), |mb| mb.to_string()),
        // SAFETY: a plain read of the heap's size.
        unsafe { sys::heap_caps_get_total_size(sys::MALLOC_CAP_SPIRAM) } > 0,
        console::PORT,
        console::RFC2217_PORT,
        serprog::PORT,
        camera.0,
        camera.1,
        camera.2,
    )
}

/// The PSRAM in the chip's own package in MB, 0 for none, as its eFuses have it, whether or
/// not this build uses it. PSRAM beside the chip on a module is not recorded there. `None`
/// for a chip whose code is not known here.
fn chip_psram_mb() -> Option<u32> {
    // Bits of eFuse block 1: where the code is, and what each value means.
    #[cfg(esp32s3)]
    // The code's third bit was added later, away from the other two.
    let (fields, sizes): (&[(usize, usize)], &[u32]) = (&[(131, 2), (179, 1)], &[0, 8, 2, 16, 4]);
    #[cfg(esp32s2)]
    let (fields, sizes): (&[(usize, usize)], &[u32]) = (&[(124, 4)], &[0, 2, 4]);
    #[cfg(esp32c5)]
    let (fields, sizes): (&[(usize, usize)], &[u32]) = (&[(83, 3)], &[0, 4, 8]);
    #[cfg(esp32c6)]
    let (fields, sizes): (&[(usize, usize)], &[u32]) = (&[], &[0]);
    #[cfg(not(any(esp32s2, esp32s3, esp32c5, esp32c6)))]
    let (fields, sizes): (&[(usize, usize)], &[u32]) = (&[], &[]);
    let (mut code, mut shift) = (0_usize, 0);
    for &(at, bits) in fields {
        let mut value = 0_u8;
        // SAFETY: reads at most 4 bits of a block that is always readable into `value`.
        let read = unsafe { sys::esp_efuse_read_block(sys::esp_efuse_block_t_EFUSE_BLK1, (&raw mut value).cast(), at, bits) };
        if read != sys::ESP_OK {
            return None;
        }
        code |= usize::from(value) << shift;
        shift += bits;
    }
    sizes.get(code).copied()
}

/// The chip's own temperature sensor, once installed: its handle, as an address.
static SENSOR: std::sync::OnceLock<usize> = std::sync::OnceLock::new();

/// The chip's temperature in °C, from its built-in sensor, which reads the die, not the room.
fn temperature() -> Option<f32> {
    let handle = *SENSOR.get_or_init(|| {
        let config = sys::temperature_sensor_config_t { range_min: 20, range_max: 100, ..Default::default() };
        let mut handle: sys::temperature_sensor_handle_t = core::ptr::null_mut();
        // SAFETY: the configuration outlives the call, which fills in the handle.
        let ok = unsafe { sys::temperature_sensor_install(&config, &mut handle) } == sys::ESP_OK
            && unsafe { sys::temperature_sensor_enable(handle) } == sys::ESP_OK;
        if ok { handle as usize } else { 0 }
    });
    if handle == 0 {
        return None;
    }
    let mut celsius = 0.0_f32;
    // SAFETY: the handle was installed and enabled above, and is never removed.
    (unsafe { sys::temperature_sensor_get_celsius(handle as sys::temperature_sensor_handle_t, &mut celsius) } == sys::ESP_OK)
        .then_some(celsius)
}

/// Where the board setting is kept.
const NAMESPACE: &str = "status";
const BOARD: &str = "board";
static NVS: std::sync::OnceLock<EspDefaultNvsPartition> = std::sync::OnceLock::new();

/// The board the Wiring tab draws: the one set on this unit, or else a guess from the chip.
fn board() -> String {
    let mut cached = BOARD_CACHED.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    cached
        .get_or_insert_with(|| {
            let mut buf = [0_u8; 32];
            NVS.get()
                .and_then(|nvs| EspNvs::new(nvs.clone(), NAMESPACE, true).ok())
                .and_then(|store| store.get_str(BOARD, &mut buf).ok().flatten().map(str::to_owned))
                .unwrap_or_else(|| guessed_board().to_owned())
        })
        .clone()
}

/// The board as last read, as the status page polls it.
static BOARD_CACHED: std::sync::Mutex<Option<String>> = std::sync::Mutex::new(None);

/// The page's name for one of its board drawings; it falls back to a table for one it
/// does not know.
fn set_board(board: &str) -> Result<String, String> {
    if board.is_empty() || board.len() > 24 || !board.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-') {
        return Err("a board is 1 to 24 letters, digits, - or _".into());
    }
    let nvs = NVS.get().ok_or("no NVS")?;
    let store = EspNvs::new(nvs.clone(), NAMESPACE, true).map_err(|err| format!("opening NVS: {err}"))?;
    store.set_str(BOARD, board).map_err(|err| err.to_string())?;
    *BOARD_CACHED.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(board.to_owned());
    Ok(format!("board set to {board}"))
}

/// An S3 with its flash inside the package (the S3 Super Mini's ESP32-S3FH4R2) is a Super
/// Mini; one with it outside (a module, as on the DevKitC-1, or a XIAO) is a DevKitC-1.
#[cfg(esp32s3)]
fn guessed_board() -> &'static str {
    let mut capacity = 0_u8;
    // SAFETY: reads a 3-bit eFuse field into a byte.
    let read = unsafe {
        sys::esp_efuse_read_field_blob(core::ptr::addr_of_mut!(sys::ESP_EFUSE_FLASH_CAP).cast(), (&raw mut capacity).cast(), 3)
    };
    if read == sys::ESP_OK && capacity != 0 { "supermini" } else { "devkitc" }
}
/// The S2 Mini is the S2 board the page draws.
#[cfg(esp32s2)]
fn guessed_board() -> &'static str {
    "s2mini"
}
#[cfg(esp32p4)]
fn guessed_board() -> &'static str {
    "other"
}
/// The C6 build's pins are the XIAO ESP32C6's.
#[cfg(esp32c6)]
fn guessed_board() -> &'static str {
    "xiao_c6"
}
/// The C5 build's pins are on the ESP32-C5-Zero's edge.
#[cfg(esp32c5)]
fn guessed_board() -> &'static str {
    "c5_zero"
}

/// Why the unit last started: `power-on`, or a crash, a watchdog or a brownout.
fn reset_reason() -> &'static str {
    // SAFETY: reads what the startup code recorded.
    match unsafe { sys::esp_reset_reason() } {
        sys::esp_reset_reason_t_ESP_RST_POWERON => "power-on",
        sys::esp_reset_reason_t_ESP_RST_SW => "restart",
        sys::esp_reset_reason_t_ESP_RST_PANIC => "panic",
        sys::esp_reset_reason_t_ESP_RST_INT_WDT => "interrupt watchdog",
        sys::esp_reset_reason_t_ESP_RST_TASK_WDT => "task watchdog",
        sys::esp_reset_reason_t_ESP_RST_WDT => "watchdog",
        sys::esp_reset_reason_t_ESP_RST_BROWNOUT => "brownout",
        sys::esp_reset_reason_t_ESP_RST_DEEPSLEEP => "deep sleep",
        _ => "other",
    }
}

/// Where the camera's USB lands: GPIO pins on the full-speed chips, a port of its own on the
/// P4's high-speed controller.
#[cfg(any(esp32s2, esp32s3))]
const USB_PINS: &str = r#""usb_dm":19,"usb_dp":20,"usb":"GPIO19, GPIO20""#;
#[cfg(esp32p4)]
const USB_PINS: &str = r#""usb":"USB 2.0 HS""#;
#[cfg(any(esp32c5, esp32c6))]
const USB_PINS: &str = r#""usb":null"#;

/// The chip ESP-IDF was built for, `esp32s3` and the like.
fn chip() -> String {
    CStr::from_bytes_until_nul(sys::CONFIG_IDF_TARGET)
        .map_or_else(|_| "an ESP32".into(), |chip| chip.to_string_lossy().into_owned())
}

/// What the dfu-remote daemon is doing and for how long, as `"dfu":…,"dfu_s":…`: null in a
/// build without it. The time counts from when the page first saw this activity, so a
/// write that moves on to its verify starts again from 0.
fn dfu_json() -> String {
    #[cfg(feature = "usb")]
    if let Some(watch) = crate::DFU_ACTIVITY.get() {
        use std::sync::Mutex;
        use std::time::Instant;
        static SINCE: Mutex<Option<(&'static str, Instant)>> = Mutex::new(None);
        let now = watch.get().wire_str();
        let mut since = SINCE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if since.map(|(was, _)| was) != Some(now) {
            *since = Some((now, Instant::now()));
        }
        let secs = since.map_or(0, |(_, at)| at.elapsed().as_secs());
        return format!(r#""dfu":"{now}","dfu_s":{secs}"#);
    }
    r#""dfu":null,"dfu_s":null"#.to_owned()
}

fn camera_json(status: &camera::Status) -> String {
    format!(
        r#"{{"power":"{}","boot_pin":"{}","usb_devices":{},"usb":[{}],"stuck_s":{},"recoveries":{},"flash_lent":{},"bootsel":"{}","usb_port":"{}","usb_fought":{},"startup":"{}","power_start":"{}","early_hold":{},"usb_adapter":"{}","bootlog":{},"bootlog_s":{},"console":[{}],{}}}"#,
        if status.powered { "on" } else { "off" },
        if status.boot_held { "held" } else { "released" },
        status.enumerated,
        status.usb_ids.iter().map(|(vid, pid)| format!(r#""{vid:04x}:{pid:04x}""#)).collect::<Vec<_>>().join(","),
        status.stuck_for.map_or_else(|| "null".to_owned(), |stuck| stuck.as_secs().to_string()),
        status.recoveries,
        status.flash_lent,
        if status.bootsel_high { "high" } else { "low" },
        if status.usb_on { "on" } else { "off" },
        status.usb_fought,
        if status.bootrom_at_start { "bootrom" } else { "normal" },
        status.power_start,
        status.early_hold,
        if status.adapter { "on" } else { "off" },
        crate::bootlog::json(),
        crate::bootlog::window(),
        (0..console::LINES).map(|line| console::clients(line).to_string()).collect::<Vec<_>>().join(","),
        dfu_json(),
    )
}

fn flash_json(driven: serprog::Driven) -> String {
    format!(r#"{{"vcc":"{}","hold":"{}"}}"#, driven.vcc.name(), if driven.hold { "driven" } else { "alone" })
}

/// dBm as quarter-dBm, rounded: 16.5 is 66.
fn quarter_dbm(text: &str) -> Option<i8> {
    let quarters = (text.parse::<f32>().ok()? * 4.0).round();
    // Only a value in range converts: NaN is in no range, and `as` would saturate.
    (f32::from(i8::MIN)..=f32::from(i8::MAX)).contains(&quarters).then_some(quarters as i8)
}

/// An action's result as the API answers it.
fn answer(result: Result<String, String>) -> String {
    match result {
        Ok(message) => format!(r#"{{"ok":true,"message":"{}"}}"#, json_escape(&message)),
        Err(error) => format!(r#"{{"ok":false,"error":"{}"}}"#, json_escape(&error)),
    }
}

fn json(req: Request<&mut EspHttpConnection<'_>>, body: &str) -> Result<(), EspIOError> {
    req.into_response(200, None, &[("Content-Type", "application/json"), ("Cache-Control", "no-store")])?
        .write_all(body.as_bytes())
}

fn json_escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for c in text.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            c if c.is_control() => out.push_str(&format!("\\u{:04x}", u32::from(c))),
            c => out.push(c),
        }
    }
    out
}
