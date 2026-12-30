defmodule RTLSDR.USB.LinuxTest do
  # against stand-ins for ehls_nerves' and ehls_kr260's USB, which say what they were asked
  use ExUnit.Case, async: true

  defmodule :"Elixir.EHLS.Nerves.USB" do
    def open(0x0BDA, 0x2832), do: {:ok, %{device: 7}}
    def open(_, _), do: {:error, :no_device}
    def control_in(d, type, r, v, i, n), do: {:ok, inspect({d.device, type, r, v, i, n})}
    def control_out(d, type, r, v, i, data), do: (send(self(), {:out, d.device, type, r, v, i, data}); :ok)
  end

  defmodule :"Elixir.EHLS.KR260.USB" do
    def start(d, endpoint, prepare: p), do: (send(self(), {:start, d.device, endpoint}); with(:ok <- p.(), do: {:ok, :stream}))
    def stop(s), do: send(self(), {:stop, s})
    def status, do: %{running: true, transfers: 12, error: nil}
  end

  test "the calls of the driver on Linux's USB" do
    Process.put(:rtlsdr_usb, RTLSDR.USB.Linux)
    usb = RTLSDR.USB.Linux
    assert usb.bulk_in_stop() == :ok
    assert RTLSDR.start() == {:error, :not_open}
    assert {:ok, 7, _} = usb.enumerate()
    assert usb.ctrl_in(7, <<0xC0, 0, 0x2148::little-16, 0x0100::little-16, 2::little-16>>, 2) == {:ok, inspect({7, 0xC0, 0, 0x2148, 0x0100, 2})}
    assert usb.ctrl_out(7, <<0x40, 0, 1::little-16, 0x0610::little-16, 1::little-16>>, <<9>>) == :ok
    assert_received {:out, 7, 0x40, 0, 1, 0x0610, <<9>>}
    :erlang.put(:rtlsdr_addr, 7)
    assert RTLSDR.start() == :ok
    assert_received {:start, 7, 0x81}
    assert_received {:out, 7, 0x40, 0, 0x2148, 0x0110, <<0x10, 0x02>>}
    assert_received {:out, 7, 0x40, 0, 0x2148, 0x0110, <<0, 0>>}
    assert RTLSDR.stats() == %{transfers: 12, errors: 0}
    assert RTLSDR.stop() == :ok
    assert_received {:stop, :stream}
    assert usb.bulk_in_stop() == :ok
    refute_received {:stop, _}
  end
end
