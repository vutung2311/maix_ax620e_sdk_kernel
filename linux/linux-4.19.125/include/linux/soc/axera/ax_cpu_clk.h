#ifndef __AX_CPU_CLK_H__
#define __AX_CPU_CLK_H__

#include <linux/types.h>

bool axera_cpu_clk_fast_available(void);
int axera_cpu_clk_fast_set_mux(u8 idx);
u8 axera_cpu_clk_fast_get_mux(void);

#endif /* __AX_CPU_CLK_H__ */
