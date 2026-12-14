/* LilyGO T3-S3: SX1262 868 MHz radio commands ("SX ...") on the host protocol. */
#pragma once
#include <stdbool.h>

bool t3_sx_command(const char *line); /* true if the line was an SX command (reply sent) */
