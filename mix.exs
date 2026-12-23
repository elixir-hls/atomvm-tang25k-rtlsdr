defmodule EHLSRTLSDR.MixProject do
  use Mix.Project

  def project do
    [
      app: :ehls_rtlsdr,
      version: "0.2.0-dev",
      elixir: "~> 1.18",
      elixirc_paths: ["lib"],
      deps: deps(),
      description: "An RTL-SDR driver for Elixir HLS on the Tang Primer 25K, on ehls_usb_host: its IQ into an FPGA pipeline",
      package: [
        licenses: ["GPL-2.0-or-later"],
        links: %{"GitHub" => "https://github.com/elixir-hls/ehls_rtlsdr"},
        files: ~w(lib mix.exs README.md LICENSE),
        exclude_patterns: [~r/__pycache__/, ~r/\.pyc$/]
      ]
    ]
  end

  def application, do: []

  defp deps do
    [
      # EHLS_USB_HOST: a working copy
      if(path = System.get_env("EHLS_USB_HOST"), do: {:ehls_usb_host, path: path}, else: {:ehls_usb_host, "~> 0.5"})
    ]
  end
end
