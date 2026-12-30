# ehls_rtlsdr

An RTL-SDR (RTL2832U + R820T / R828D) driver for [elixir-hls](https://github.com/elixir-hls/elixir-hls):
Elixir opens and tunes the RTL-SDR, its IQ goes from USB into an FPGA pipeline (`usb_bulk_in()`)
without passing through the CPU. The USB host is the application's choice:

| Board | USB host | In the application |
|---|---|---|
| Tang Primer 25K (AtomVM) | in the FPGA, [ehls_usb_host](https://github.com/elixir-hls/ehls_usb_host) | the dependency `:ehls_usb_host`, the block package `EHLS.USBHost` |
| KR260 (Nerves) | the board's USB ports, Linux's | the block package `EHLS.KR260.USB`, and `config :ehls_rtlsdr, usb: RTLSDR.USB.Linux` |

```elixir
{:ehls_rtlsdr, "~> 0.2"}
```

```elixir
RTLSDR.open(82_500_000, 0)   # bus reset (and a PHY reset if it does not answer), enumeration
                             # (directly or behind a hub), RTL2832U + R82xx init at 960 kS/s;
                             # gain in 0.1 dB, 0 = the tuner's AGC
RTLSDR.open(82_500_000, 0, 2_400_000)   # at another sample rate (225,001..300,000 or 900,001..3,200,000)
RTLSDR.start()               # the stream on: IQ bytes (I, Q, I, Q, offset binary)
RTLSDR.tune(80_000_000)      # true when the tuner's PLL locked
RTLSDR.gain(402)             # tuner gain while streaming (0 = AGC)
RTLSDR.stats()               # %{transfers: n, errors: n} of the stream
RTLSDR.debug()               # the USB host's state, to print
RTLSDR.stop()
```

The driver is Elixir (lib/rtlsdr.ex), on the few functions `RTLSDR.USB` asks of a USB host:
control transfers for the chips' registers, the bulk IN stream for the IQ. It sets the RTL2832U up and drives the R82xx tuner through the RTL2832U's I2C, as
librtlsdr does: the tuner's registers are kept in a shadow, and the PLL setup reads the VCO
fine tune and the lock bit back and retries, so the values written depend on the tuner's
answers. The shadow and the device's address live in the process that called `open/2`: tune
and set the gain from that process.

An application run on the Tang with the scripts by hand names both packages in its hls.env
(`EHLS_BLOCKS=../ehls_usb_host:../ehls_rtlsdr`).

## Checks

`test/ref/transfers.sh` compares the driver with the C driver it replaced (test/ref/c/, the
port of librtlsdr from usb-rtl-sdr-tv): both run on a mock USB that records every vendor
control transfer and answers reads by the same rule, over 200 cases (seeds steering the
lock bit, the VCO fine tune and the filter calibration; FM, HF, VHF and UHF frequencies;
AGC and fixed gains). The transfers (wValue, wIndex, data) and the results must be
identical.

```sh
test/ref/transfers.sh        # gcc and Elixir on the host
```

## Example

`examples/sdr_capture.ex`: `usb_bulk_in()` as an instance's result, a slice of the IQ read back to
memory and summed up.

```sh
cd examples
H=../../ehls_tang25k_riscv/scripts
$H/build_kernel.sh lib/sdr_capture.ex && $H/build_soc.sh && $H/build_atomvm.sh && $H/flash.sh vm lib
$H/build_ex.sh sdr_capture SdrCapture && $H/run.sh sdr_capture
```

## License

GPL-2.0-or-later (see [LICENSE](LICENSE)): the driver (lib/rtlsdr.ex) is a port of librtlsdr
(osmocom rtl-sdr / rtl-sdr-blog, `librtlsdr.c` and `tuner_r82xx.c`, GPL-2.0-or-later), whose
copyrights are at the top of the file. Up to 0.1.0 the package was marked Apache-2.0 by mistake.

An application built with this package (its AVM pack) goes out under the GPL as a whole; with
Apache-2.0 packages (elixir_hls, ehls_tang25k_riscv, ehls_usb_host, ...) that is the
GPL-3.0-or-later.
