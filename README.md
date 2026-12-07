# LightHABTracker

LightHABTracker is one of the most affordable, smallest, lightest, powerful and open source dual-band APRS trackers available, purpose-built for High Altitude Balloon (HAB) flights. It makes tracking weather balloons, model rockets, RC aircraft, and anything else that flies simple and easy.

Unlike single-radio trackers, LightHABTracker carries **two radio modules** so it can beacon on **two bands**: **LoRa APRS (UHF)** via an SX1268 / SX1262 radio module and **AFSK APRS (VHF)** via an Si4463 radio module. The two radios transmit one at a time, each on its own configurable schedule. It reports location, altitude, temperature, humidity and pressure to the internet via LoRa APRS iGates / [APRS-IS](http://status.aprs2.net) or direct to another amateur radio, powered by a solar panel/super capacitors or batteries.

Because LightHABTracker is open source you can add your own custom sensors via I2C pins.

<img src="images/lighthab_tracker_front.jpg" width="600">

LightHABTracker comes in **two hardware variants** that differ only in the LoRa radio module. Everything else (MCU, VHF radio, GPS, sensor, pyro outputs, pinout) is identical, and both share this repository:

| Variant | LoRa module | LoRa frequency range | Flight sketch | Order |
| --- | --- | --- | --- | --- |
| **LightHABTracker 1.0** (433 MHz) | [EBYTE E22-400M22S](https://www.cdebyte.com/products/E22-400M22S) (SX1268) | 410–493 MHz | [`hab-tracking-lora-afsk-aprs`](hab-tracking-lora-afsk-aprs) | https://shop.qrp-labs.com/aprs/LightHABTracker |
| **LightHABTracker 1.0 (868/915/923 MHz)** | [EBYTE E22-900M22S](https://www.cdebyte.com/products/E22-900M22S) (SX1262) | 850–930 MHz | [`hab-tracking-lora-afsk-aprs_868_915_923`](hab-tracking-lora-afsk-aprs_868_915_923) | https://shop.qrp-labs.com/lora/LightHABTracker900 |

Choose the 433 MHz variant if you want to be heard by the existing worldwide **LoRa APRS iGate network on 433.775 MHz**. Choose the 868/915/923 MHz variant if 433 MHz is not available to you, or if you run your own LoRa receiver / iGate in the 868, 915 or 923 MHz band.

**Note :** Antennas and batteries are **not included** in the package. The board provides SMA Female antenna connectors and a 3 x AA battery holder, so you can attach your own antennas and batteries (Energizer Ultimate Lithium recommended).

**Important :** LightHABTracker uses the amateur 2 meter (VHF) band for AFSK APRS, which requires an amateur radio license everywhere. For LoRa:
- **433 MHz variant** : 70 cm is an amateur band; an amateur license may be required if 433 MHz is not an ISM band in your country.
- **868/915/923 MHz variant** : these are license-free SRD/ISM bands in most countries, but they come with **power and duty-cycle limits** that apply regardless of license (for example in Europe 869.400–869.650 MHz allows max 500 mW ERP and 10 % duty cycle, while 868.000–868.600 MHz allows only 25 mW ERP and 1 %). In Europe 868 MHz is **not** an amateur band, so an amateur license does not raise these limits. In the US, 902–928 MHz is both ISM and the 33 cm amateur band.

Check your local regulations before using it.

<img src="images/lighthab_tracker_battery_holder.jpg" width="600">

If you need other trackers, check out the rest of the family:

**LightAPRS 2.0 (AFSK):** https://github.com/lightaprs/LightAPRS-2.0

**LightTracker 1.1 433MHz (LoRa):** https://github.com/lightaprs/LightTracker-1.1-433

Also if you need an iGate or Digipeater, check out:

**LightAPRS Gateway (AFSK) 1.0:** https://github.com/lightaprs/LightAPRSGateway-1.0/

**LightGateway (LoRa) 1.0:** https://github.com/lightaprs/LightGateway-1.0

<!-- TODO: add pinout diagram, e.g. <img src="images/lighthabtracker-pinout.png" width="600"> -->


## Features

- **Dual-band transmission** : LoRa APRS (UHF) and AFSK APRS (VHF) beacons from two onboard radios, each independently configurable and enable/disable-able. The radios transmit one at a time, each on its own schedule.
- **Automatic flight phase detection** : Detects READY TO LAUNCH, ASCENDING, DESCENDING and LANDED phases using short/long moving averages of altitude, and adjusts beacon intervals for flight vs. ground automatically.
- **Landing prediction** : Predicts and beacons the landing location during descent.
- **Cutdown / pyro control** : Two pyro channels with a remotely triggered, secret-protected cutdown command received over LoRa.
- **Onboard environmental sensor** : BME280 reports temperature, humidity and barometric pressure; barometric altitude is used as a fallback when there is no GPS fix.
- **Recovery aids** : Buzzer and flash LED that activate after landing (with day/night and altitude awareness to save battery).
- **Power management** : Battery voltage monitoring with low-power mode and GPS standby to extend life after landing.
- **High-altitude GPS** : GPS configured for high-altitude balloon mode so it keeps reporting above the standard altitude limit. (up to 80 km)

<img src="images/lighthab_tracker_high_altitude_35000_meters.png" width="600">

## Basic Features

- **Software** : Open Source
- **Weight** : 36 grams (without batteries & antennas)
- **Dimensions** : 56 mm x 75 mm
- **IDE** : Arduino
- **Platform** : ARM Cortex-M0+ (Arduino M0)
- **MCU** : ATSAMD21G18
- **Flash** : 256 kB
- **Ram** : 32 kB
- **Operating Frequency** : 48 MHz
- **Operating Voltage** : 3.3 Volt
- **Input Voltage** : 2.7 (min) - 16 Volt via USB or VBat pin
- **Sensor** : BME280 (pressure, temperature and humidity)
- **LoRa Radio Module (UHF), 433 MHz variant** : [EBYTE E22-400M22S](https://www.cdebyte.com/products/E22-400M22S) (SX1268), 410–493 MHz (configurable by code)
- **LoRa Radio Module (UHF), 868/915/923 MHz variant** : [EBYTE E22-900M22S](https://www.cdebyte.com/products/E22-900M22S) (SX1262), 850–930 MHz (configurable by code)
- **LoRa Max Power** : 22 dBm (configurable by code)
- **VHF Radio Module (AFSK)** : Si4463
- **VHF Operating Frequency** : 144-146 MHz (configurable by code)
- **VHF Low Pass Filter** : Available (7 elements)
- **VHF Max Radio Power** : 20 dBm
- **Antenna Connectors** : SMA Female (Antennas not included)
- **GPS** : [Quectel L96](https://www.quectel.com/product/gnss-l96/) (GPS+GLONASS+Galileo)
- **Cutdown / Pyro** : 2 channels
- **Other** : Buzzer, Status LED, Flash LED, Battery voltage monitoring
- **Battery Holder** : 3 x AA (Batteries not included)
- **Extended Pins** : I2C, Analog

<img src="images/lighthab_tracker_antenna_connectors.jpg" width="600">

## Configuration

To programme LightHABTracker, all you need is a USB (Type-C) cable, a few installations and configurations.

### 1.Install Arduino IDE

Download and install [Arduino IDE](https://www.arduino.cc/en/Main/Software). If you have already installed Arduino, please check for updates. Its version should be at least v1.8.13 or newer.

### 2.Configure Board

- Open the **Tools > Board > Boards Manager...** menu item.
- Type "Arduino SAMD" in the search bar until you see the **Arduino SAMD Boards (32-Bits Arm Cortex-M0+)** entry and click on it.

![image](https://user-images.githubusercontent.com/48382675/135891280-ad4eb226-dc00-4ff9-8332-a57fa986d16f.png)

**IMPORTANT:** Do not use the latest version. Choose version **1.8.12**. If you choose later versions, you may get a "**bin/avrdude: bad CPU type in executable**" error.

- Click **Install** .
- After installation is complete, close the **Boards Manager** window.
- Open the **Tools > Board** menu item and select **Arduino SAMD Boards (32-Bits Arm Cortex-M0+) -> Arduino M0** from the list.

![image](https://user-images.githubusercontent.com/48382675/135892579-8fb214f0-07ad-485d-9aba-d51d7acf9a16.png)

### 3.Copy Libraries & Compile Source Code

You are almost ready to programme LightHABTracker :)

- First download the repository to your computer using the green "[Code -> Download ZIP](https://github.com/lightaprs/LightHABTracker-1.0/archive/refs/heads/main.zip)" button and extract it.
- Open the flight sketch that matches **your hardware variant**:
  - **433 MHz board** : "[hab-tracking-lora-afsk-aprs](hab-tracking-lora-afsk-aprs)" folder
  - **868/915/923 MHz board** : "[hab-tracking-lora-afsk-aprs_868_915_923](hab-tracking-lora-afsk-aprs_868_915_923)" folder

  The two sketches are identical apart from the LoRa radio driver (SX1268 vs. SX1262) and the default LoRa frequency. Uploading the wrong one will fail at start-up with a LoRa initialization error, it will not damage the board.
- You will notice some folders in the "libraries" folder. You have to copy these folders (libraries) into your Arduino libraries folder on your computer. Path to your Arduino libraries:

  **Windows** : This PC\Documents\Arduino\libraries\

  **Mac** : /Users/\<username\>/Documents/Arduino/libraries/

<img src="images/lightaprs-library-copy.png" width="600">

  The included libraries are: `ZeroAPRS`, `ZeroSi4463`, `RadioLib`, `TinyGPSPlus`, `SparkFun_BME280`, `Arduino-MemoryFree` and `LightHABLib`.

**IMPORTANT :** LightHABTracker uses additional libraries compared to other Light* trackers. Even if you copied libraries for another board before, copy these again. Otherwise you will get a compile error.

- Then open the `.ino` file (`hab-tracking-lora-afsk-aprs.ino` or `hab-tracking-lora-afsk-aprs_868_915_923.ino`) with Arduino IDE and change your settings:
  - Set your **callsign** and **SSID** in `afskConfig` (VHF) and `loraConfig` (UHF).
  - Enable/disable each radio with the `enabled` flag, and set frequencies, intervals, comment and status message.
  - (Optional) Configure cutdown in `cutDownConfig` (set `enabled` and a `secret`).
  - **868/915/923 MHz board only** : set `loraConfig.frequency` for your region. There is no single worldwide LoRa APRS channel in this band like 433.775 MHz, so use a frequency that is legal where you fly and that your own receiver / iGate listens on. The sketch defaults to **915.000 MHz**, the "US" LoRa APRS channel used by the [CA2RXU LoRa APRS tracker / iGate firmware](https://github.com/richonguzman/LoRa_APRS_iGate) (same SF12 / 125 kHz / CR 4:5 settings as 433.775 MHz). Typical alternatives are **869.525 MHz** (Europe, 869.400–869.650 MHz sub-band) and **923.000 MHz** (Asia / Oceania, 920–925 MHz in many countries). If you use the European 868.000–868.600 MHz sub-band, also lower `outputPower` to 14 dBm or less (25 mW ERP limit). See the comment block above `loraConfig` in the sketch.
- Click **Verify** (If you get compile errors, check the steps above).

<img width="468" alt="image" src="https://user-images.githubusercontent.com/48382675/192628201-8b7449dc-74b6-4869-8e89-a8d5a3fbbcb8.png">

### 4.Upload

- First attach the proper antennas to your tracker. The radio modules may be damaged if operated without an antenna, since the power has nowhere to go.
- Connect LightHABTracker to your computer with a USB cable, then you should see a COM port under the **Tools->Port** menu item. Select that port.
- Click **Upload**
- Your tracker is ready to launch :)

## Support

If you have any questions or need support, please contact support@lightaprs.com

## Wiki

### General

* **[F.A.Q.](https://github.com/lightaprs/LightHABTracker-1.0/wiki/F.A.Q.)**

### Features

* **[Cutdown & Pyro Outputs](https://github.com/lightaprs/LightHABTracker-1.0/wiki/Cutdown-&-Pyro-Outputs)**
* **[Landing Prediction](https://github.com/lightaprs/LightHABTracker-1.0/wiki/Landing-Prediction)**
