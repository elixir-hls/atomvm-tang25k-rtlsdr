defmodule RTLSDRTest do
  use ExUnit.Case, async: true

  test "a sample rate the RTL2832U does not take stops open before the USB is touched" do
    for rate <- [225_000, 300_001, 900_000, 3_200_001, 0, 2.4e6] do
      assert_raise ArgumentError, ~r/a sample rate of 225,001..300,000 or 900,001..3,200,000/, fn ->
        RTLSDR.open(82_500_000, 0, rate)
      end
    end
  end
end
