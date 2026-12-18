# Red Alert Alarm Watcher

**Give your existing alarms a way to reach you when you are away.**

Red Alert Alarm Watcher is a Raspberry Pi Pico W / Pico 2 W project that listens for the sound of household alarms and can send an email when it recognizes one. Instead of replacing a working smoke alarm or buying a smart-home hub, you build a small listening device that works alongside audible alarms you already own.

- [Quick start](./Alarm-Watcher-Quick-Start.md)
- [Detailed user manual](./Alarm-Watcher-Manual.md)

An alarm sounding in an empty house may go unheard. Red Alert Alarm Watcher is designed to give you another chance to learn about it and take appropriate action—even when you are at work, running errands, or away from home.

## How it works

1. A microphone connected to the Pico listens for alarm tones and repeating beep patterns.
2. Built-in detection looks for common smoke and carbon monoxide (CO) alarm patterns. Other audible alarms can be taught to the device using its learning feature.
3. When a sound is recognized, the device shows its status locally and can send an email. It can also send an update when the alarm sound stops.
4. Open the device's web page on your local network to view status, adjust settings, learn sounds, and review event information.

Detection depends on the alarm's sound, placement, background noise, and settings. Not every alarm or sensor will be recognized. Test each one in its installed location.

## Features

- **Works alongside existing audible alarms:** No need to replace a compatible sounding alarm with a smart model or connect wires to it.
- **No smart-home hub required:** Email alerts work without Home Assistant or other smart-home hardware. The Red Alert Alarm Watcher device, power, Wi-Fi, internet, and email configuration are still required.
- **Smoke and CO pattern detection:** Built-in rules listen for common alarm beep patterns; other repeating or continuous tones can also be detected.
- **Learn additional alarm sounds:** Teach the watcher suitable audible alarms, such as a gas, water-leak, or other alert. The source must make a recognizable sound; a silent sensor cannot be heard.
- **Email notifications:** Receive messages when an alarm is recognized and when the sound stops. Optional repeat notifications can be configured.
- **Optional sound clip:** Attach a short WAV recording to alarm emails when enabled and available.
- **Local display and web interface:** Check device status and configure detection, email, and other settings from a browser on the local network.
- **Adjustable detection:** Tune sensitivity and detection settings to suit the room and the alarm.
- **Alarm history and details:** Review recorded events and information about how an alarm was recognized.
- **Optional Home Assistant integration:** Send the alarm state to an existing Home Assistant installation. This integration is not needed for email alerts.
- **Settings backup and restore:** Save and restore supported detection settings, display settings, and learned tones.
- **Testing and recovery features:** A simulated alarm helps test notification settings, and the software includes network-recovery and watchdog features.

## Examples

These are illustrative possibilities, not promises of detection or a substitute for emergency services.

### Smoke alarm while everyone is out

A smoke alarm begins sounding while the house is empty. If Red Alert Alarm Watcher recognizes it and email is working, it can send a message to the owner, who can contact emergency services or arrange for a safe check. An earlier notification could make a difference when minutes matter.

### A water alarm near the washing machine

A compatible audible water alarm sounds because of a leak. After its sound has been successfully learned and tested, Red Alert Alarm Watcher may email the homeowner while they are away, giving them an opportunity to arrange help before more water accumulates.

### A CO alarm when nobody is home

A CO alarm sounds while the family is out. A notification can help them avoid entering and contact the fire department or the appropriate emergency service from a safe location. A notification that the sound has stopped does **not** establish that the building is safe.

## Hardware and connectivity

- Raspberry Pi Pico W or Pico 2 W running MicroPython
- MAX9814 microphone module
- SH1106 I2C OLED display and a setup pushbutton
- Power supply and the necessary wiring and enclosure
- Wi-Fi and internet access, plus configured email delivery, for remote email alerts
- Existing alarms that sound loudly and distinctly enough for the microphone to hear

Home Assistant is optional. This is a build-it-yourself listening device, not a feature added to an alarm without hardware.

## Wi-Fi setup

Enter Wi-Fi credentials from the device's setup page. It supports one primary network and up to three secondary networks; the primary is tried before the secondary networks unless the device is reconnecting to its last-used network. The credentials are stored on the device in `wifi.json`. Leave a password blank to keep the saved password for an unchanged network, or select **Clear saved password** to remove it.

Optionally, edit `WIFI_SSID` and `WIFI_PASSWORD` near the top of `app.py` to specify a fallback network. Replace both placeholders; use an empty password for an open network. The fallback is tried only after all saved networks fail, including when reconnecting. These credentials remain in the source file, so keep it private and do not publish it with real credentials.

## Email setup

On the device's web page, open **Email settings** and enter the SMTP server, port, TLS setting, username, password, and recipients. Enable email alerts, then use **Save & send test email** and confirm delivery. Existing email settings from older versions are reused. The page highlights missing settings; an SMTP server without authentication can use a blank username and password.

The password is stored on the device and is not shown again in the form. The local web interface is unencrypted, so configure it only on a trusted network. SMTP TLS does not verify server certificates on the Pico; disabling TLS also sends email and credentials unencrypted.

## Uploading configuration files

The **Firmware / JSON file upload** section accepts a JSON file of up to 16 KB and replaces the file with the same exact name on the Pico, then reboots. File names may contain letters, numbers, underscores and hyphens before `.json`. The upload checks JSON syntax, not whether the settings are suitable for that file; use a known-good configuration. The previous file is retained with a `.bak` suffix and may contain passwords. Uploading Wi-Fi settings can change how the device reconnects.

## Important safety and reliability notes

Red Alert Alarm Watcher is a supplementary, experimental project; it is **not a certified life-safety device, a replacement for properly installed and maintained smoke or CO alarms, or a professional monitoring service**. It does not detect smoke, gas, CO, or water directly. It listens for sounds made by other devices, and it does not automatically call emergency services.

Missed detections and false alerts are possible. Performance depends on alarm pattern and volume, microphone placement, distance, doors, background noise, configuration, and device operation. Power, Wi-Fi, internet, email service, or phone notification failures can prevent remote alerts. Listening and alarm emails are paused while learning an alarm sound, and other device activity can cause brief listening gaps. An alarm-stop email only means the sound is no longer detected; it does not mean the danger is over.

Follow alarm manufacturers' instructions and local safety requirements. Test the complete setup regularly using the alarm's test function and confirm that the email reaches the intended recipients. A simulated test email alone does not prove that a real alarm can be heard. In a suspected emergency, follow the alarm's safety instructions and contact the appropriate emergency service from a safe place.

## Privacy and publishing

The microphone listens to the room, and optional sound clips may capture other sounds or conversations. Tell household members, choose recipients carefully, and consider disabling clips if privacy is a concern.

Before publishing code or configuration, remove any real Wi-Fi credentials, email passwords, tokens, and other private information. Rotate any credentials that have already been exposed.
