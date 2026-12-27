# Changelog

## 0.2.0 (unreleased)

Needs elixir_hls 0.4.

- **Renamed:** the package `atomvm_tang25k_rtlsdr` is `ehls_rtlsdr`. The module `RTLSDR` keeps its name.
- **Breaking:** the USB host is the application's choice and no longer comes with this package: on the Tang Primer 25K the application
  has `{:ehls_usb_host, "~> 0.5"}` in its dependencies too. `config :ehls_rtlsdr, usb: RTLSDR.USB.Linux` takes Linux's, on a board with Nerves.
- **Breaking:** `RTLSDR.stats/0` gives `%{transfers: n, errors: n}`, not `{packets, naks, errors}`.
- `RTLSDR.open/3`: the sample rate as its third argument, 960 kS/s without it (#3).
- The spectrum is the right way round: the tuner's low IF is set up as librtlsdr does (#5).

## 0.1.1

As `atomvm_tang25k_rtlsdr`. The license is GPL-2.0-or-later, as the driver is a port of librtlsdr; 0.1.0 was marked Apache-2.0 by mistake (#2).

## 0.1.0 (2026-11-20)

The driver: open, tune, gain, the IQ into a pipeline.
