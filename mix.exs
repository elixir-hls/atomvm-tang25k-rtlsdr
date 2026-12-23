defmodule EHLSRTLSDR.MixProject do
  use Mix.Project

  def project do
    [
      app: :ehls_rtlsdr,
      version: "0.2.0-dev",
      elixir: "~> 1.18",
      elixirc_paths: ["lib"],
      description: "An RTL-SDR driver for Elixir HLS: its IQ from USB into an FPGA pipeline",
      package: [
        licenses: ["GPL-2.0-or-later"],
        links: %{"GitHub" => "https://github.com/elixir-hls/ehls_rtlsdr"},
        files: ~w(lib mix.exs README.md LICENSE),
        exclude_patterns: [~r/__pycache__/, ~r/\.pyc$/]
      ]
    ]
  end

  def application, do: []
end
