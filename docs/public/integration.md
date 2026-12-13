# Radio integration

## Overview

The station asks a Radio to tune, change mode, key or release transmit.
IcomCiv and YaesuFt817 translate those requests to their protocols.
ChannelControl sequences scan preparation, channel changes and transmit
preparation against the capabilities reported by Radio.

## Ownership and execution

One control task owns each Radio and its SerialLink. Do not pipeline calls or
invoke these synchronous methods from an audio callback or interrupt. The serial
link and Clock must outlive the radio, including its destructor. A destructor's
best-effort unkey is not a checked release of transmit authority.

Implement SerialLink::read_available as a nonblocking bounded read.
Implement write_all with a bounded transport policy. The adapter must return
failures rather than wait indefinitely. Clock::now_ms is monotonic milliseconds;
sleep_ms may block the control task, not the audio task. Millisecond comparisons
support unsigned wrap for intervals below half the counter range.

## Choose the protocol explicitly

Construct IcomCiv for an IC-9100 or YaesuFt817 for an FT-817. A USB serial device
or audio interface does not identify a radio model. A DigiRig can serve several
radios with different command protocols.

For Icom, pass IcomCivConfiguration to configure. Set enabled, endpoint name,
baud and the radio/controller CI-V addresses. Defaults are 7C and E0. Check the
returned Status before issuing operations. Do not assume these addresses suit
another Icom model.

For Yaesu, use the configuration declared in
[yaesu_ft817.hpp](../../include/radio_control/yaesu/yaesu_ft817.hpp). Its audio
input selection determines the required operating mode; the DATA input uses DIG
rather than microphone USB. Read the configuration and capability contracts
before selecting a parked scan.

## Calls and failures

### Radio::key(settle)

`Status key(std::chrono::milliseconds settle = normal_transmit_settle) noexcept`
prepares the selected audio path, keys the radio, confirms transmit, and waits
before the caller supplies audio. `IcomCiv` and `YaesuFt817` implement this call.

| Parameter or result | Meaning |
| --- | --- |
| `settle` | Whole milliseconds from 0 through 299999. The default is 100 ms. Use zero when the owning control task schedules its own wait. |
| `invalid_argument` | The duration is negative or reaches the existing 300 s software transmit limit. No port is opened, command sent, state changed, or delay performed. |
| `busy` | An earlier transmission or recovery still owns the radio. Its original transmit deadline is retained. |
| `timeout` | Transmit confirmation used the time needed for settling, or the clock woke after the transmit limit. The driver attempts checked unkey and recovery before returning. A recovery failure is returned instead if RX could not be established. |
| Other failures | Configuration, transport, receive/transmit confirmation, or radio-specific preparation failed. Check the returned status and recover before retrying. |
| Success | An enabled radio confirmed transmit and completed the requested wait within the software limit. After argument validation, a disabled radio returns success without I/O. |

The software transmit interval begins when the PTT-on command is sent. Neither
confirmation nor settling starts a fresh interval. `Clock::sleep_ms` must return
to the owner: this software check cannot release a radio while the control task
or its clock adapter is stalled. Keep the radio's own transmit timeout enabled.

```cpp
const auto keyed = radio.key(std::chrono::milliseconds{100});
if (!keyed.is_ok())
{
    return keyed; // Do not start modem audio after a failed key.
}
// The owning task may now start its audio path. It must later check unkey().
```

Use one owning control task. The radio, serial link and clock must remain alive
through the synchronous call and subsequent unkey. This method allocates no
memory and must not run on an audio callback or in an interrupt.

Each operation returns Status or Result. A missing acknowledgement or readback
is a failure; it is not proof that the radio stayed unchanged. Keep the station
inhibited until a checked recovery establishes a usable state. Configure a
radio's own transmit timeout separately: software cannot unkey hardware while
the controller is powered off.

ChannelControl uses readback where the radio supports it. CI-V VFO selection has
no direct active-VFO query; the station checks its effect through frequency.
The FT-817 swaps VFOs rather than selecting A or B. Its scan policy uses logical
receive/transmit roles and frequency confirmation. These are different protocol
capabilities, not interchangeable command encodings.

## Validation boundary

Host tests cover command encodings, replies, failures and scan/key sequencing.
They cannot establish RF output, hardware unkey behavior, actual CAT latency or
whether parked split scanning suppresses PA-filter relay movement. Those require
a control operator and the actual radio. This package preparation does not add
new hardware qualification claims.
