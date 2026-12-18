# Red Alert Alarm Watcher

**Don't replace your alarms. Teach Red Alert to listen for them.**

Red Alert Alarm Watcher is a **source-available, personal/non-commercial-use** DIY, Wi-Fi-connected audio monitoring project built on the **Raspberry Pi Pico 2 W**. It listens for compatible audible alarm patterns and can send an email notification when it recognizes one. It is designed to add another opportunity to respond when an existing alarm sounds and nobody is nearby to hear it.

> [!IMPORTANT]
> **This is supplemental DIY monitoring, not a certified life-safety product.** It does not sense smoke, carbon monoxide, gas, or water directly, cannot prevent or extinguish a fire, and must not replace required certified detectors or professional monitoring. Detection and delivery may fail; test the full setup regularly.

## Highlights

- **Smoke and CO alarm recognition:** listen for compatible repeating audible patterns.
- **Sound Wizard:** learn additional tonal and repeating alerts without manually writing a separate detector for each sound.
- **Editable sound fingerprints:** save a new learned alert or refine its detected frequency and timing settings.
- **More alarm types:** potential use cases include car alarms, sump-pump *high-water alarms*, water-leak alarms, and other audible warning devices, after learning and testing their sounds.
- **Email notifications:** send alerts when a recognized sound begins and when it stops; optional short WAV audio clips can accompany supported messages.
- **Local web interface:** view listening status, review alarm history, manage learned sounds, tune detection, and check device status.
- **OLED screen:** see local status without opening a browser.
- **Optional Home Assistant integration:** share alarm state with an existing Home Assistant installation.

## Sound Wizard: teach it a new alarm

1. Open **Sound Wizard** in the device's interface.
2. Play the sound of the alarm that you want Red Alert to recognize.
3. Let Sound Wizard listen and derive a **sound fingerprint** based on characteristics such as tone and beep timing.
4. **Save** the learned alarm, or **edit** its settings to refine matching.
5. Test the resulting profile using the actual alarm in its installed location.

Learned profiles are useful only for *audible* warnings. For example, a sump-pump high-water alarm may be learnable, but silent pump failure cannot be detected by a microphone. Background noise and physical placement can also affect recognition.

## How it works

```text
Existing audible alarm
        |
        v
MAX9814 microphone --> Pico 2 W sound analysis --> Recognized pattern?
                                                     |
                                                     v
                                           Email notification
                                                     |
                                         Optional WAV sound clip

Local OLED + web dashboard: status, settings, and alarm history
Optional Home Assistant integration
```

Red Alert monitors audio. It matches suitable sounds against built-in and learned patterns; a recognized event can trigger an email containing information about the detected alarm. A later message may indicate when the audible sound stopped. **A stopped sound does not establish that the danger has passed.**

## Hardware used in the prototype

One of each of the following components is used in the example build:

| Component | Example product |
| --- | --- |
| **Raspberry Pi Pico 2 W** | [Raspberry Pi Pico 2 W](https://www.raspberrypi.com/products/raspberry-pi-pico-2/?variant=pico-2-w) |
| Solderable gold-plated breadboard PCB | [Amazon B09WZXHMDG](https://www.amazon.com/dp/B09WZXHMDG) |
| 1.3-inch I2C OLED, SH1106, 128 x 64 | [Amazon B0C3L54TL6](https://www.amazon.com/dp/B0C3L54TL6) |
| MAX9814 microphone with AGC amplifier | [Amazon B0G1RGBRWH](https://www.amazon.com/dp/B0G1RGBRWH) |
| 2-pin momentary tactile push button, 6 x 6 x 5 mm | [Amazon B0G5Q9RPJW](https://www.amazon.com/dp/B0G5Q9RPJW) |

Additional supplies include connecting wire, power, mounting hardware, and an optional 3D-printed enclosure. Some component listings may be multipacks; the quantity used in the device is not necessarily the purchase quantity.

**Pico 2 W only:** the original Raspberry Pi Pico W does **not** have sufficient resources for this implementation. The Raspberry Pi Pico 2 without wireless is also not the intended board.

## Software

- Raspberry Pi **Pico 2 W** running **MicroPython**
- Audio pattern analysis and stored sound profiles
- Local browser-based configuration and monitoring
- Email alert support with optional audio samples
- Optional Home Assistant reporting

The actual firmware release, wiring diagrams, configuration files, and installation instructions should be added to this repository alongside the source code. **This README is an overview, not a substitute for validated installation instructions.**

## Suggested repository layout

```text
RedAlertAlarmWatch/
├── README.md
├── LICENSE                  # if a license is chosen
├── .gitignore
├── src/                     # Pico 2 W MicroPython firmware
├── docs/                    # build, wiring, setup, and Sound Wizard guides
├── images/                  # product and interface screenshots
└── enclosure/               # 3D printing files, if shared
```

The folders above are a suggested organization, **not** a statement that those files have already been published.

## Privacy and security

- Do **not** commit Wi-Fi passwords, SMTP credentials, Gmail app passwords, access tokens, or personal email addresses.
- Use a local, untracked configuration file and share an example with placeholders instead.
- Do not publish screenshots showing device MAC addresses, private network details, or personal information.
- Audio clips may contain speech or other sounds from the surrounding room. Enable and share them thoughtfully.
- Treat the local web interface as a configuration surface; avoid exposing it directly to the public internet.

## Limitations and safety

- Red Alert Alarm Watcher is **not** a smoke detector, CO detector, fire alarm, water detector, burglar alarm, or emergency dispatch service.
- False positives and missed alerts are possible. Compatibility with every third-party device is **not guaranteed**.
- Power loss, microphone placement, loud background noise, Wi-Fi outages, internet problems, and email service failures may prevent notifications.
- Sound learning can interrupt normal listening; do not rely on it as continuous professional monitoring.
- Keep certified alarms installed, maintained, and tested. Verify recognition **and** email delivery using each real alarm.
- In an emergency, follow the instructions for your certified alarms and contact local emergency services from a safe location.

## Project status

**DIY prototype / in development.** Documentation and publicly available firmware should be treated as evolving until a tested release is published.

## Contributing

Ideas, bug reports, and suggestions for additional *audible* alarm patterns are welcome. When reporting problems, remove all credentials and identifying details from logs and screenshots.

## License

**RedAlertAlarmWatch Personal and Non-Commercial Use License, Version 1.0.** See the [LICENSE](LICENSE) file for the complete terms.

- **Permitted:** individuals may download, run, study, modify, and share this software for their own personal, non-commercial projects, subject to the license conditions and required attribution.
- **Not permitted without separate written permission:** selling the software, bundling it with paid products or services, paid installations/support, or other commercial or business use, including internal business operations.
- **All other rights reserved.** The project is **source-available**, not OSI-approved open-source software. A public repository does not change the license restrictions.
- **No warranty or certified safety function:** this experimental project is provided without warranties, and must not replace certified alarms or emergency monitoring.
