#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p checks12/host-bin
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Wno-misleading-indentation -Ifirmware12/test/fake -Ifirmware12/main firmware12/main/pwm_driver.cpp firmware12/test/pwm_driver_test.cpp -o checks12/host-bin/pwm
checks12/host-bin/pwm
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Ifirmware12/main firmware12/test/aux_servo_test.cpp -o checks12/host-bin/aux
checks12/host-bin/aux
sh firmware12/components/motion/tests/run.sh
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Ifirmware12/main firmware12/test/gate_policy_test.cpp -o checks12/host-bin/gate
checks12/host-bin/gate
