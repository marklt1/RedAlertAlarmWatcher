# Red Alert Alarm Watcher — Quick Start

This is the short route from the source files to a working, tested watcher. For detailed settings, maintenance, troubleshooting, and safety guidance, see the [full user manual](./Alarm-Watcher-Manual.md).

> **Safety first:** Red Alert Alarm Watcher is an experimental, supplementary listening device. It is not a certified smoke, CO, gas, or water detector, and it does not replace alarms or professional monitoring. Keep required alarms installed and maintained. Detection and email delivery are not guaranteed.

## What you need

- Raspberry Pi Pico W or Pico 2 W with MicroPython.
- MAX9814 microphone module.
- SH1106 I2C OLED display.
- Momentary pushbutton, hookup wire, and a suitable power supply.
- A 2.4 GHz Wi-Fi network and internet access for remote email alerts.
- A computer with Thonny (or another way to copy files to the Pico).

## 1. Wire the device

Disconnect power while wiring.

| Part | Connect to Pico |
|---|---|
| MAX9814 OUT | GP26 / ADC0, physical pin 31 |
| MAX9814 VDD | 3V3(OUT), physical pin 36 |
| MAX9814 GND | AGND, physical pin 33 |
| SH1106 SDA | GP0, physical pin 1 |
| SH1106 SCL | GP1, physical pin 2 |
| OLED VCC / GND | 3V3 / GND |
| Setup button | GP14, physical pin 19, to GND, physical pin 18 |

The button uses the Pico's internal pull-up; no external resistor is required. Leave the microphone's gain pin and AR pin open for the default configuration.

## 2. Copy the program onto the Pico

1. Install the MicroPython firmware appropriate for your Pico W or Pico 2 W using Thonny's MicroPython device setup.
2. In Thonny, connect to the Pico and open the device filesystem.
3. Copy `src\main.py` and `src\app.py` to the top level of the Pico's filesystem, keeping those exact names. `main.py` is the startup loader; it runs `app.py`.
4. If you have a `boot.py` from a project release, copy it too. The supplied `src\boot.py` may be empty; the loader and application files are the essential program files.
5. Reboot or reconnect power.

Keep the two program files from the same project release. Don't rename them or place them in a subfolder.

## 3. Connect Wi-Fi

Let the program start normally. If it has no saved network, it still starts listening; once running, hold the setup button for about **5 seconds**. The device reboots into setup mode.

1. Join the Wi-Fi network named **AlarmWatch_Setup** from your phone or computer. It is open by default and has no internet access.
2. Open **http://192.168.4.1** if the setup page does not appear automatically.
3. Select the home network, enter its password, and press **Save and restart**.
4. Rejoin your normal Wi-Fi. Find the Pico's IP address on its OLED or in your router's device list, then open `http://<Pico-IP>/` in a browser on the same network.

The setup page can save one primary and up to three secondary networks. The device stores Wi-Fi credentials on its filesystem. Setup mode times out and restarts after 10 minutes if you do not save.

> Holding the button **while powering up** is a loader maintenance/safe-exit action and can prevent the program from starting. To open the Wi-Fi portal from a running device, use the 5-second hold above.

## 4. Set up email

On the main page, expand **Email settings**:

1. Enable email alerts.
2. Enter your provider's SMTP server, port, TLS option, username, password, and one or more recipients (separate recipients with commas).
3. With TLS enabled, port **465** uses implicit TLS; other ports, commonly **587**, use STARTTLS.
4. Leave username and password both blank only if your SMTP server permits unauthenticated sending.
5. Select **Save & send test email** and confirm that it arrives.

The password is stored on the Pico; a blank password field on a later visit keeps the saved one unless you select **Clear saved SMTP password**. The Pico does not verify SMTP server certificates. With TLS disabled, email and credentials travel unencrypted. Use only a trusted local network to configure the device.

## 5. Check detection and test

1. Place the microphone near enough to hear the alarm, but not directly against it. Avoid enclosing or obstructing the microphone.
2. On the main page, confirm that **Listening** is shown, the microphone is healthy, and the sound-level values change when you make a sound.
3. Press the actual alarm's test button and watch the page for a detected alarm. Test each alarm in its installed location.
4. Confirm the alarm email arrives. Do not rely on **Simulate alarm** as an acoustic test: it sends alarm and stopped emails without making the real alarm sound.
5. If you teach a new sound, see **Learn an alarm tone** in the [full manual](./Alarm-Watcher-Manual.md). Detection and alarm emails are paused while learning.

## Essential controls

- **Short button tap while running:** reboot.
- **Hold button about 5 seconds while running:** reboot into Wi-Fi setup.
- **Alarm detection:** adjust sensitivity, confirmation cycles, continuous-tone duration, other-beep detection, and how long the alarm notice stays visible.
- **Alarm log:** view recent events and, when available, how each alarm was recognized.
- **Alarm notice:** dismiss the on-screen “alarm was heard” notice; this does not change the alarm itself.
- **Settings backup:** on the Learned alarm tones card, download or restore detection settings, OLED options, and learned tones. It does **not** include Wi-Fi, email, or Home Assistant credentials.

## Before relying on it

- Test every actual alarm and verify the complete email path periodically.
- Keep alarms powered, installed, and maintained according to their manufacturers' instructions.
- Make sure the Pico stays powered and has reliable Wi-Fi.
- Treat an alarm-stop email as “the sound is no longer being detected,” not as proof that the area is safe.
- In an emergency, follow the alarm's instructions and contact the appropriate emergency service from a safe location.
