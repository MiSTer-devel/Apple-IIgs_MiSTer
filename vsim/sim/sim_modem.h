// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

class Vemu;

void sim_modem_init(int listen_port, const char* dir_path);
void sim_modem_clock(Vemu* top);
void sim_modem_shutdown(void);
