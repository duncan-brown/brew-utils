# One-wire probe tester for the bench Uno

Prints the ROM and temperature of every DS18B20 on D2 once a second, or says
nothing answered and whether the data line idles high. Used to tell a dead
probe from a bad plug or socket without the Pi in the loop.

Wiring: probe red to 5V, black to GND, yellow to D2, and a 2.2–4.7 kΩ
resistor from D2 to 5V. Build and load with PlatformIO from this directory:

```bash
pio run -t upload
```

then read the Uno's port at 57600 baud. The ROM is printed in wire order; the
Pi names the same device with the six serial bytes reversed, so
`28-35F856B5013C01` here is `28-3c01b556f835` in `/sys/bus/w1/devices`.
