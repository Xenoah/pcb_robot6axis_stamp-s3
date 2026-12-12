#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
for mode in 1 0; do
 g++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-misleading-indentation -DCONFIG_MR6_PWM_MCPWM="$mode" -Ifirmware/test/fake -Ifirmware/main firmware/main/pwm_driver.cpp firmware/test/pwm_driver_test.cpp -o "/tmp/mr6-revd-pwm-$mode"
 "/tmp/mr6-revd-pwm-$mode"
done
sh firmware/components/motion/tests/run.sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Ifirmware/main firmware/test/gate_policy_test.cpp -o /tmp/mr6-revd-gate
/tmp/mr6-revd-gate
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-misleading-indentation -DCONFIG_MR6_SSD1306=1 -DCONFIG_MR6_SSD1306_ADDRESS=0x3c -Ifirmware/test/fake -Ifirmware/main firmware/main/oled.cpp firmware/main/oled_pixels.cpp firmware/test/oled_test.cpp -o /tmp/mr6-revd-oled
/tmp/mr6-revd-oled checks/oled-frame.pbm
