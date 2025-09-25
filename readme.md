\# PSG9080 Python Driver



A complete Python driver for the \*\*Hantek/FeelTech PSG9080\*\* function generator, wrapping its serial protocol into a clean, Pythonic API.



\## Features



\* Communicates with PSG9080 over \*\*pyserial\*\* (`115200 8N1`).

\* Implements all documented commands:



&nbsp; \* Channel output control

&nbsp; \* Waveform, frequency, amplitude, duty, offset, phase

&nbsp; \* Modulation (AM, FM, PM, FSK, etc.)

&nbsp; \* Sweep, VCO, burst, sync, memory slots

&nbsp; \* Pulse width/period, polarity, trigger

&nbsp; \* Measurement and counter access

\* Helper functions for:



&nbsp; \* Frequency unit conversions

&nbsp; \* Safe channel selection

&nbsp; \* Robust handling of `:ok` firmware ACKs

\* Context manager support (`with PSG9080(opts) as psg: ...`).

\* High-level \*\*`configure\_basic()`\*\* convenience method.



\## Requirements



\* Python 3.8+

\* \[pyserial](https://pypi.org/project/pyserial/)



Install with:



```bash

pip install pyserial

```



⚠️ \*\*Note:\*\* If you have the wrong `serial` package installed, you may need to uninstall it:



```bash

pip uninstall -y serial

pip uninstall -y pyserial \&\& pip install -U pyserial

```



\## Usage



\### Basic Example



```python

from psg9080\_driver import PSG9080, OpenOptions, Waveform



opts = OpenOptions(port="COM5", baudrate=115200, timeout=0.8)



with PSG9080(opts) as psg:

&nbsp;   # Disable outputs

&nbsp;   psg.set\_output(False, False)



&nbsp;   # Configure CH1: 10 kHz sine, 1 Vpp

&nbsp;   psg.configure\_basic(

&nbsp;       1,

&nbsp;       waveform=Waveform.SINE,

&nbsp;       frequency\_hz=10\_000,

&nbsp;       amplitude\_vpp=1.0,

&nbsp;       output\_on=True,

&nbsp;   )



&nbsp;   # Query back frequency

&nbsp;   print("CH1 frequency:", psg.get\_frequency(1))



&nbsp;   # Turn off output

&nbsp;   psg.set\_output(False, False)

```



\### Direct Command Use



```python

\# Enable CH2 only

psg.set\_output(False, True)



\# Set CH2 square wave, 1 MHz, 2 Vpp

psg.set\_waveform(2, Waveform.SQUARE)

psg.set\_frequency(2, 1\_000\_000)

psg.set\_amplitude(2, 2.0)



\# Measure input frequency (high band)

freq = psg.get\_measurement\_frequency\_hz()

print("Measured frequency:", freq)

```



\## API Highlights



\* `set\_output(ch1\_on: bool, ch2\_on: bool)`

\* `set\_waveform(ch: int, wf: Waveform)`

\* `set\_frequency(ch: int, hz: float)`

\* `set\_amplitude(ch: int, vpp: float)`

\* `set\_duty(ch: int, percent: float)`

\* `set\_phase(ch: int, degrees: float)`

\* `set\_mod\_types(ch1: ModType, ch2: ModType)`

\* `set\_sweep(channel, sweep\_time\_ms, direction, mode\_log)`

\* `get\_frequency(ch: int) -> float`

\* `get\_amplitude(ch: int) -> float`

\* `get\_output() -> (bool, bool)`



See the source for the full list of supported commands.



\## License



MIT License — © 2025 Gert Lauritsen



