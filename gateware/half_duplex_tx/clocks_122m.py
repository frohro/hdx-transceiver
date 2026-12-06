# nextpnr-ice40 --pre-pack clock constraints for the 122.88 MHz half-duplex TX core.
# Constrains PLLOUTGLOBALA (clk_122m = 122.88 MHz), PLLOUTGLOBALB (clk_61m = 61.44 MHz),
# input reference clock (clk = 30.72 MHz), and runtime SPI clock (spi_sck = 16.0 MHz).

for net_name, _net in ctx.nets:
    if net_name in ("clk", "clk_30m"):
        ctx.addClock(net_name, 30.72)
    elif net_name == "clk_122m" or net_name.endswith(".clk_122m"):
        ctx.addClock(net_name, 122.88)
    elif net_name == "clk_61m" or net_name.endswith(".clk_61m"):
        ctx.addClock(net_name, 61.44)
    elif net_name == "spi_sck" or net_name.endswith(".spi_sck"):
        ctx.addClock(net_name, 16.0)
