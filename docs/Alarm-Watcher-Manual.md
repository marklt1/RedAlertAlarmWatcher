# Red Alert Alarm Watcher — User Manual

Red Alert Alarm Watcher is a MicroPython application for a Raspberry Pi Pico W or Pico 2 W. It listens to audible alarms through a MAX9814 microphone, identifies supported repeating alarm patterns, and can report recognized sounds by email and optionally to Home Assistant. A small OLED and a browser-based local interface provide status and configuration.

This guide covers hardware, installation, setup, operation, settings, maintenance, and troubleshooting.

## Contents

- [Read this first](#read-this-first)
- [How the watcher works](#how-the-watcher-works)
- [Hardware and assembly](#hardware-and-assembly)
- [Installing or updating the software](#installing-or-updating-the-software)
- [Wi-Fi setup](#wi-fi-setup)
- [Using the web page](#using-the-web-page)
- [Alarm detection settings](#alarm-detection-settings)
- [Learning another alarm sound](#learning-another-alarm-sound)
- [Email alerts](#email-alerts)
- [Optional Home Assistant integration](#optional-home-assistant-integration)
- [Files, backup, and firmware updates](#files-backup-and-firmware-updates)
- [Tips for reliable operation](#tips-for-reliable-operation)
- [Troubleshooting](#troubleshooting)
- [Privacy and security](#privacy-and-security)
- [Safety and limitations](#safety-and-limitations)

## Read this first

**This is a supplementary DIY project, not a certified life-safety device, a replacement for required alarms, or a professional monitoring service.** It does not directly detect smoke, carbon monoxide (CO), gas, or water. It listens for sounds produced by other devices. It may miss an alarm, recognize an unrelated sound, stop working, or fail to deliver a notification.

Keep all smoke, CO, gas, and water alarms installed and maintained as their manufacturers direct. Follow local safety requirements. A sound-stop message means only that the watcher no longer detects the sound; it does not mean the hazard has passed. In a suspected emergency, follow the alarm's instructions and contact emergency services from a safe location.

## How the watcher works

1. The microphone supplies audio to the Pico's ADC.
2. The application analyzes short audio frames for tone frequency, tone strength, level, and the timing of beeps.
3. Built-in logic recognizes common smoke and CO alarm patterns. Learned tones can recognize other suitable audible alarm patterns.
4. When a pattern is confirmed, the watcher records an event, updates the OLED and web page, and—if configured—sends an email and/or Home Assistant state.
5. The watcher marks the alarm sound stopped after it has not detected the tone for about 20 seconds. The web page can retain a separate “alarm was heard” notice for later review.

The microphone and Pico must be operating, and the sound must be sufficiently distinct at the microphone. The project is designed to listen continuously, but web/network operations and learning can introduce listening gaps. Learning deliberately pauses ordinary alarm detection and email handling.

## Hardware and assembly

### Supported components

- Raspberry Pi Pico W or Pico 2 W.
- MAX9814 microphone amplifier module.
- SH1106 I2C OLED, normally 128 × 64 pixels.
- Momentary pushbutton for reboot and setup.
- Stable power supply and suitable enclosure.

### Wiring

Power off before wiring. Physical pin numbers below refer to the Pico board.

| Component signal | Pico connection |
|---|---|
| MAX9814 OUT | GP26 / ADC0, physical pin 31 |
| MAX9814 VDD | 3V3(OUT), physical pin 36 |
| MAX9814 GND | AGND, physical pin 33 |
| MAX9814 gain pin | Leave open for 60 dB; connect to GND for 50 dB or VDD for 40 dB |
| MAX9814 AR pin | Leave open |
| OLED SDA | GP0, physical pin 1 |
| OLED SCL | GP1, physical pin 2 |
| OLED VCC / GND | 3V3 / GND |
| Setup button | GP14, physical pin 19, to GND, physical pin 18 |

The setup button uses the Pico's internal pull-up, so no external resistor is required. The application checks OLED addresses 0x3C and 0x3D.

The microphone's placement matters as much as its wiring. Leave its sound opening unobstructed. Avoid placing it directly against a loud alarm or where machinery and routine beeps dominate. The enclosure's vent and acoustic path must not block the microphone.

## Installing or updating the software

### New installation

1. Install MicroPython firmware suitable for your Pico W or Pico 2 W. Thonny's MicroPython device setup can install the correct firmware.
2. Connect to the device filesystem using Thonny or an equivalent MicroPython tool.
3. Copy `src\main.py` and `src\app.py` to the top level of the Pico filesystem. Keep their exact filenames and use matching files from the same project release.
4. The supplied `src\boot.py` may be empty; `main.py` is the startup loader and runs `app.py`.
5. Reboot. The device should start the application and attempt to connect to a saved Wi-Fi network.

Do not rename the files or put them in a directory on the Pico. The loader runs the large `app.py` in pieces to reduce memory fragmentation, which is especially important for TLS email handshakes.

### Updating through the web interface

When the device is online, the **Firmware / JSON file upload** section accepts program files. Choose the exact file name (`app.py`, `main.py`, or `boot.py`) and upload; the device writes it and reboots. Update `main.py` and `app.py` as a matched pair when a release changes both.

If an update fails or the web interface is unavailable, connect with Thonny and copy the files directly. The loader's hardware watchdog normally restarts a stalled program. For safe recovery and Thonny behavior, see [Troubleshooting](#troubleshooting).

## Wi-Fi setup

### Entering setup mode

While the application is running, press and hold the GP14 setup button for about **5 seconds**. The device writes a setup flag and restarts into setup mode. A short press instead reboots normally.

> Holding GP14 low while powering up can cause `main.py` to skip the application as a maintenance/safe-exit action. Use the 5-second hold while the program is running to enter the Wi-Fi portal. If the device is already stopped at the MicroPython prompt, release the button and restart normally.

### Connecting to a network

1. Join the **AlarmWatch_Setup** access point from a phone or computer. The default access point is open and does not provide internet access.
2. The setup page may open automatically. Otherwise navigate to **http://192.168.4.1**.
3. Select an available network, choose the slot to fill, enter the SSID and password, and select **Save and restart**.
4. Reconnect your phone/computer to your regular network. Find the Pico's IP address on the OLED or in the router's client list and browse to `http://<Pico-IP>/`.

The setup page provides one primary and up to three secondary Wi-Fi networks. The primary is normally tried first; the last-used network is prioritized on reconnection. A blank password keeps a saved password when the SSID is unchanged. Use **Clear saved password** to remove it. Setup mode reboots after 10 minutes without a save.

An optional fallback SSID/password can be set near the top of `src\app.py`. It is tried after saved networks fail. Never publish real credentials in source files; if you edit them, keep the modified file private.

## Using the web page

The main page is served over HTTP on the local network. Open the Pico's IP address in a browser connected to the same network.

### Status and alarm information

- The top status area shows the device location, local time if synchronized, Wi-Fi name, and IP address.
- **Alarm sounding** indicates a currently recognized alarm. When the tone ends, an “alarm was heard” notice remains for the configured latch time or until dismissed.
- **Sound level**, **Loudest tone**, and **Tone strength** summarize recent audio. A missing tone value can simply mean no clear tone is present.
- **Listening** includes the current candidate pattern, recent beeps, the microphone state, analysis/listening statistics, longest listening pauses, and the room's learned idle level.
- **Alarm log** lists recent events, newest first. Available detail links explain how an event was recognized. The clock may initially be unsynchronized; times are meaningful after NTP synchronization.

Use the **Auto-refresh every 30 seconds** option if you want the page to update itself. While the device is actively processing a sound, sending email, or learning, it may serve a short “busy” page or delay a full refresh. Listening takes priority.

### Acknowledging a notice and using the button

- **Dismiss** clears the web/OLED “alarm was heard” notice; it does not affect a real alarm, email, or the alarm log.
- A short setup-button tap reboots the device.
- A 5-second setup-button hold while running restarts into Wi-Fi setup.

### Other cards

- **Sound clip:** when clip capture is available, play or download the most recent five-second WAV clip. Clips may be unavailable if memory is constrained.
- **Device:** set an optional location label, flip the OLED, choose detailed/summary OLED view, or reboot.
- **Email alerts:** configure email (see [Email alerts](#email-alerts)).
- **Home Assistant:** configure the optional integration (see [Optional Home Assistant integration](#optional-home-assistant-integration)).
- **System:** check RAM and flash use, CPU clock, chip temperature, Wi-Fi signal, uptime, display, and last restart. For improved reception, orient the vented side toward the Wi-Fi source; the antenna is behind the display, opposite the USB input.
- **Debug log:** turn on event logging, view or download it, or enable heap maps for deeper memory troubleshooting. Leave heap maps off during normal operation.
- **Firmware / JSON file upload:** upload program files or supported JSON configuration files.

### Simulate alarm

**Simulate alarm** exercises the email/event path by generating a software alarm and, about 20 seconds later, a stopped event. It does not play a sound or prove that the microphone can hear a real alarm. Use the alarm's own test function for acoustic testing.

## Alarm detection settings

The **Alarm detection** card saves changes as they are made.

- **Sensitivity:** High is more receptive to weaker/noisier signals and may increase false detections. Low is more selective. Medium is the default.
- **Confirm smoke / CO alarms after complete beep cycles:** sets how many repeated pattern cycles to confirm. The UI offers 3–6 cycles; the current saved default may be 2 for older/configured installations. More cycles can reduce false alerts but delay confirmation.
- **Alarm for a steady tone lasting:** optionally treats a sufficiently long continuous tone as an alarm. This can be useful for suitable devices, but household appliance beeps or other tones can trigger it. Choose Off or a longer duration if this causes false alarms.
- **Also alarm on other regular beeping:** enables broader detection beyond the built-in smoke/CO patterns. This can catch additional alerts but may also recognize unrelated repeating beeps.
- **Keep the “alarm was heard” notice:** controls how long the post-event notice remains. “Never” means it stays until manually dismissed; it does not mean the device will keep sending or sounding an alarm.

Built-in pattern descriptions in the page are guides, not a promise that every product using that pattern will be recognized. Some alarms use different patterns, pitch ranges, or voice messages.

### Room idle level

The watcher records the quietest room level it has observed and uses that baseline in some detection decisions. After moving the unit or changing the room substantially, use **reset** next to the idle level so it can measure the new environment. Let the room return to its normal quiet state after resetting.

## Learning another alarm sound

Use learning for an audible water, gas, car, or other alarm that the built-in patterns do not identify. It cannot learn from a silent sensor or a device that does not make a suitable sound.

1. Open **Learn an alarm tone** from the Learned alarm tones card.
2. Select **Start**. The watcher listens for about 30 seconds; begin sounding the source promptly.
3. Make the actual alert sound, using its test function if available. Keep it sounding through several complete cycles. A one-time CO test-button press may provide only a few beeps; follow the page's guidance if the result asks for more.
4. Wait for analysis. Learning can take additional processing time; the result page reloads after about 15 seconds. You can finish early once enough cycles have been captured.
5. Review the recognized pitch and pattern, select a name and alert type, adjust values only if you understand them, and save.
6. Test the learned tone again at its normal installed location and verify the expected notification.

While learning, **ordinary alarm detection and email handling are paused**. Do not start learning when you need continuous monitoring. A report of the last learning run can be downloaded as CSV, and may be emailed using the Learn page. Up to 16 learned tones can be stored; each can be edited, disabled, or deleted.

Learned-tone advanced fields describe pitch/tolerance, beeps per group, beep/gap/pause timing, and confirmation cycles. `0` beeps per group represents a steady tone. Leave faint-alarm detection disabled for ordinary alarms; it is intended for a learned alarm that is only slightly louder than the room's baseline. Wide pitch tolerances can match television, voices, and music, so keep the range as narrow as the real alarm allows.

## Email alerts

Email is optional, but requires working Wi-Fi/internet and an SMTP service that accepts the supplied configuration. In **Email alerts**, configure:

- **Enable email alerts.**
- **SMTP server address** and **port** provided by your email provider.
- **SSL/TLS:** when enabled, port 465 uses implicit TLS; any other port uses STARTTLS (commonly 587).
- **Username and password:** both must be supplied for authenticated SMTP. Both may be blank only if the server allows unauthenticated mail.
- **Recipient:** one address or multiple comma-separated addresses.
- **Attach a sound clip:** optionally attach a five-second WAV to alarm/test messages when the clip buffer is available. The stopped message does not include a clip.
- **Gmail device tag:** optionally add the device's MAC-based ID to Gmail recipients using plus addressing, helping distinguish multiple devices.
- **Repeat alarm email:** optionally repeat while the same alarm remains sounding.

Use **Save & send test email** to validate the SMTP connection, authentication, and delivery. A successful test does not prove that acoustic detection works. The device also checks whether the server responds at startup and periodically; the page reports email server reachability and recent send errors.

The password is stored on the device and is not redisplayed. Leave the password field blank to retain the saved value; select **Clear saved SMTP password** to erase it.

**Transport limitation:** the Pico does not verify SMTP server certificates. Disabling TLS sends email contents and any credentials unencrypted. The local configuration page is also HTTP, not HTTPS. Keep setup and use on a trusted network; do not expose the device's web interface or SMTP credentials to an untrusted network.

## Optional Home Assistant integration

Home Assistant is not required for detection or email. To enable it, expand **Home Assistant settings** and enter:

- The Home Assistant host name or IP address (without a URL path).
- Port, normally 8123.
- A Home Assistant long-lived access token.
- An entity prefix and keep-alive interval (10 to 86,400 seconds).

The integration pushes a `binary_sensor.<prefix>_alarm` entity, immediately on alarm-state changes and periodically as a keep-alive. It reports alarm state, type, tone frequency, location, and a short message. Set a device location on the Device card to distinguish multiple watchers. Check the Home Assistant card's status after saving.

Treat the long-lived token as a password. It is stored on the Pico and is not included in the settings backup.

## Files, backup, and firmware updates

### Settings backup

The **Download settings** control in the Learned alarm tones card saves detection options, OLED options, and learned tones. Uploading the backup replaces those supported values. It does not include Wi-Fi, SMTP, device location, debug, or Home Assistant settings/credentials. Keep backups private if their contents contain anything sensitive.

### JSON uploads

The **Firmware / JSON file upload** section can replace a JSON file on the Pico. JSON uploads are limited to 16 KB and must have valid JSON syntax plus the exact target filename. The firmware uploader does not validate that arbitrary JSON contents are appropriate for the selected setting. The previous JSON file is kept as a `.bak` file and may contain passwords. A JSON upload reboots the device.

Use the settings backup/restore feature for detection, OLED, and learned-tone settings. Avoid manually editing internal JSON files unless you understand their format and have a recoverable backup.

### Program uploads and recovery

The program files are `app.py` (application) and `main.py` (startup loader). Keep them matched to the same release. If updating over the web, upload each needed file with its exact name; the upload reboots the Pico. If something goes wrong, use Thonny and the USB connection to copy known-good files back.

The hardware watchdog cannot be disabled after it starts and is intended to recover from a stalled program. For Thonny maintenance, the loader documents two approaches:

- Hold GP14 to GND while powering up to skip the application and stop at the MicroPython prompt without starting the watchdog.
- Create a file named `nowdt.flag` on the Pico to run without the watchdog while debugging.

**Remove `nowdt.flag` when maintenance is finished.** With that file present, the device cannot recover from a hung program. The button-at-power-up path is a maintenance exit, not the normal way to enter the Wi-Fi portal.

## Tips for reliable operation

1. **Test in place.** Test each real alarm from its installed location, with doors and normal background noise as they usually are. Confirm both recognition and actual email delivery.
2. **Choose microphone placement deliberately.** Use a clear acoustic path to the alarms; avoid enclosing the microphone, placing it beside a noisy appliance, or positioning it so far away that the alarm is barely above ambient sound.
3. **Start with defaults.** Change one detection setting at a time and repeat the same real alarm test. High sensitivity and broader “other beeps” detection can increase false alerts.
4. **Relearn the room after moving the device.** Reset the idle level after relocation or a meaningful room-noise change.
5. **Keep the network dependable.** Use stable power and Wi-Fi with good signal. The browser displays the IP and signal quality; the device can attempt network recovery, but recovery cannot fix a failed router, internet service, or email provider.
6. **Check test messages periodically.** SMTP credentials, provider policy, Wi-Fi, and recipient filtering can change. A one-time test is not a permanent guarantee.
7. **Use labels for multiple devices.** Set a location in the Device card and consider the Gmail tag or distinct recipients.
8. **Keep software files paired.** Back up the current files and settings before an update; do not mix loader and application versions.
9. **Use diagnostic features only when needed.** The Debug log can help identify pattern and network problems. Heap maps consume memory and can slow email operations; leave them disabled except during troubleshooting.
10. **Protect the microphone's privacy.** Sound clips can capture conversations or other room audio. Tell household members and disable clips if they are unnecessary.

## Troubleshooting

| Symptom | Checks and actions |
|---|---|
| OLED is blank or says no display | Check OLED power, ground, GP0 SDA, GP1 SCL, and the SH1106 module. The application supports I2C address 0x3C or 0x3D. |
| “NO MICROPHONE SIGNAL” | Check MAX9814 OUT to GP26, VDD to 3V3, and GND to AGND. Confirm the module is powered and its output is not disconnected. |
| Device has no Wi-Fi/IP | Check the router credentials and 2.4 GHz coverage. Use the running-device 5-second button hold to enter setup, save the correct network, and restart. For a weak signal, reposition the unit and orient its antenna side toward the router. |
| Setup page does not open | Confirm the phone/computer joined `AlarmWatch_Setup`, then manually browse to `http://192.168.4.1`. The setup access point does not provide internet. |
| Web page does not load | Ensure your browser is on the same LAN, use the current IP shown on the OLED/router, and include `http://`. The device may briefly report “busy” while listening to a candidate pattern or sending mail; wait and retry. |
| Test email fails | Confirm email is enabled, host/port are correct, TLS matches the provider, username/password are both correct or both blank, and recipients are comma-separated correctly. Read the page's latest email error. Some providers require an app-specific password or SMTP permission. |
| Test email works but no alarm message | A test email checks mail delivery, not listening. Test the actual audible alarm in place and review the Listening data, alarm log, tone strength, and debug log. Confirm that email is enabled. |
| False alarms from household sounds | Lower sensitivity, turn off broader other-beep detection, turn off or lengthen the continuous-tone alarm, and adjust microphone placement. Change one item at a time and retest. |
| Learned tone is not detected | Repeat learning with the actual alarm, several full cycles, and a quieter test environment if possible. Verify the tone is enabled, the location is within microphone range, and its pitch/timing are repeatable. |
| Device restarts or Thonny loses connection | A watchdog reset can occur after a fault or hang. For file maintenance, use the GP14-at-power-up safe exit. If using `nowdt.flag`, remove it afterward; the watcher otherwise lacks watchdog recovery. |
| Email contains no clip | Clip attachments are optional. Check the Email settings checkbox and the Sound clip card; a clip can be unavailable when memory is constrained or capture failed. |

For deeper diagnosis, enable **Record debug events**, reproduce the problem, then download the Debug log from the Debug card. Debug text can include device status and network/error details; review it before sharing. Enable heap maps only when specifically diagnosing memory issues.

## Privacy and security

- Wi-Fi passwords, SMTP passwords, and Home Assistant tokens are stored in files on the Pico. Physical access to the board or a filesystem dump can expose them.
- The browser interface uses unencrypted HTTP. Do not configure the device from an untrusted network and do not forward its web port from the internet.
- SMTP TLS certificates are not verified by the device; TLS protects the connection from passive reading but does not authenticate the server certificate.
- Sound clips may capture conversations and are sent to configured email recipients when enabled. Use clips only with appropriate household consent and recipients.
- Before publishing source or backups, remove Wi-Fi credentials, SMTP passwords, Home Assistant tokens, and private debug data. Rotate any credentials that have been exposed.

## Safety and limitations

The watcher only listens for sound; it does not sense the hazardous condition directly, trigger the original alarm, or contact emergency services. It depends on working power, hardware, software, sound propagation, network connectivity, internet access, and email/Home Assistant service. It can miss alarms, generate false alerts, or have brief listening interruptions. Alarm sounds and patterns vary by product and country.

Use it only as an extra notification path. Keep certified alarms operational, follow their manuals and local rules, test the whole installation regularly, and never treat a notification—or the end of one—as a determination that a building is safe.
