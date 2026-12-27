defmodule EHLSRTLSDR.MixProject do
  use Mix.Project

  def project do
    [
      app: :ehls_rtlsdr,
      version: "0.2.0",
      elixir: "~> 1.18",
      elixirc_paths: ["lib"],
      deps: deps(),
      description: "An RTL-SDR driver for Elixir HLS: its IQ from USB into an FPGA pipeline",
      package: [
        licenses: ["GPL-2.0-or-later"],
        links: %{"GitHub" => "https://github.com/elixir-hls/ehls_rtlsdr"},
        files: ~w(lib mix.exs README.md CHANGELOG.md LICENSE),
        exclude_patterns: [~r/__pycache__/, ~r/\.pyc$/]
      ]
    ]
  end

  def application, do: []

  # (elixir-hls: the builds take an application's packages by it)
  defp deps do
    [
      # ELIXIR_HLS: a working copy
      if(path = System.get_env("ELIXIR_HLS"), do: {:elixir_hls, path: path}, else: {:elixir_hls, "~> 0.4"})
    ]
  end
end
