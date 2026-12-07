library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package vcu_pkg is
    type car_status_t is (
        ST_INIT,
        ST_STARTIN,
        ST_BUSSIN,
        ST_DRIVE
    );

    constant BUSSIN_MS       : unsigned(15 downto 0) := to_unsigned(2000, 16);
end package vcu_pkg;