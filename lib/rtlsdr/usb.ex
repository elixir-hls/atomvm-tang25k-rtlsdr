# SPDX-License-Identifier: GPL-2.0-or-later
defmodule RTLSDR.USB do
  @moduledoc """
  What the driver asks of a USB host. The application's config names the module:

      config :ehls_rtlsdr, usb: RTLSDR.USB.Linux     # Linux's USB (a board with Nerves)

  Without it `:usb_host`, the host in the FPGA (ehls_usb_host), a dependency of the application.
  """

  @doc "The port reset."
  @callback bus_reset() :: :ok | {:error, term()}
  @doc "The PHY reset, after a bus reset that failed."
  @callback phy_reset() :: term()
  @doc "Finds the RTL-SDR and gives it its configuration: its address for the calls below, and what is known of it."
  @callback enumerate() :: {:ok, address :: term(), device :: term()} | {:error, term()}
  @doc "Control transfers: the 8 bytes of the SETUP packet, then the bytes to read or the data."
  @callback ctrl_in(address :: term(), setup :: binary(), count :: non_neg_integer()) :: {:ok, binary()} | term()
  @callback ctrl_out(address :: term(), setup :: binary(), data :: binary()) :: :ok | term()
  @doc "The bulk IN stream of an endpoint into the pipeline's `usb_bulk_in()`."
  @callback bulk_in_start(address :: term(), endpoint :: 1..15, toggle :: boolean()) :: :ok | term()
  @callback bulk_in_stop() :: :ok
  @doc "Since the start: transfers (or packets) done, NAKs (0 where the host does not tell), errors."
  @callback bulk_in_stats() :: {non_neg_integer(), non_neg_integer(), non_neg_integer()}
  @doc "The host's state, to print."
  @callback debug() :: term()
end
