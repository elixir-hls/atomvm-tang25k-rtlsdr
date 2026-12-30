# SPDX-License-Identifier: GPL-2.0-or-later
defmodule RTLSDR.USB.Linux do
  @moduledoc """
  The RTL-SDR on a USB port of a board with Nerves: Linux has enumerated it, ehls_nerves does its control
  transfers, the board's `usb_bulk_in()` (`EHLS.KR260.USB`) takes the stream into the FPGA. The device and the
  stream belong to the calling process, as the driver's own state does.
  """
  @behaviour RTLSDR.USB
  @compile {:no_warn_undefined, [EHLS.KR260.USB, EHLS.Nerves.USB]}
  alias EHLS.KR260.USB, as: Stream
  alias EHLS.Nerves.USB

  # RTL2832U with the vendor's IDs
  @vendor 0x0BDA
  @products [0x2838, 0x2832]
  @epa_ctl 0x2148

  # (Linux resets the port as it enumerates)
  @impl true
  def bus_reset, do: :ok
  @impl true
  def phy_reset, do: :ok

  @impl true
  def enumerate, do: open(@products)

  defp open([product | rest]) do
    case USB.open(@vendor, product) do
      {:ok, dev} ->
        Process.put(__MODULE__, %{dev: dev, stream: nil})
        {:ok, dev.device, dev}

      _ when rest != [] ->
        open(rest)

      error ->
        error
    end
  end

  @impl true
  def ctrl_in(_address, <<type, request, value::little-16, index::little-16, _::16>>, n),
    do: USB.control_in(dev(), type, request, value, index, n)

  @impl true
  def ctrl_out(_address, <<type, request, value::little-16, index::little-16, _::16>>, data),
    do: USB.control_out(dev(), type, request, value, index, data)

  @impl true
  def bulk_in_start(_address, endpoint, _toggle) do
    with %{} <- Process.get(__MODULE__, {:error, :not_open}),
         {:ok, stream} <- Stream.start(dev(), 0x80 + endpoint, prepare: &empty_fifo/0) do
      Process.put(__MODULE__, %{Process.get(__MODULE__) | stream: stream})
      :ok
    end
  end

  # the device samples all the time: its FIFO, full by then, is emptied just before the first transfer
  defp empty_fifo do
    with :ok <- USB.control_out(dev(), 0x40, 0, @epa_ctl, 0x0110, <<0x10, 0x02>>),
         :ok <- USB.control_out(dev(), 0x40, 0, @epa_ctl, 0x0110, <<0, 0>>),
         do: :ok,
         else: (_ -> {:error, :device})
  end

  @impl true
  def bulk_in_stop do
    with %{stream: s} = st when s != nil <- Process.get(__MODULE__) do
      Process.put(__MODULE__, %{st | stream: nil})
      Stream.stop(s)
    end

    :ok
  end

  @impl true
  def bulk_in_stats do
    s = Stream.status()
    {s.transfers, 0, if(s.error, do: 1, else: 0)}
  end

  @impl true
  def debug, do: Stream.status()

  defp dev, do: Process.get(__MODULE__).dev
end
