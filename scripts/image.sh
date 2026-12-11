# SPDX-License-Identifier: GPL-3.0-or-later

# The one definition of the tool image tag; every script sources this.
# FPGA_IMAGE in the environment overrides it.
FPGA_IMAGE="${FPGA_IMAGE:-b210-open-fpga:0.3.0}"
