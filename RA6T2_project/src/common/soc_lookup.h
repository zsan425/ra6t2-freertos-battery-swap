#ifndef __SOC_LOOKUP_H__
#define __SOC_LOOKUP_H__

#include <stdint.h>

/* SOC 查表：与 RA2E1 (BMS_new) 的 VoltToSOC 完全一致，RA2E1 无需改动 */
#define SOC_TABLE_SIZE 23

typedef struct {
    uint16_t voltage_mv;
    uint8_t  soc;
} soc_point_t;

static const soc_point_t soc_table[SOC_TABLE_SIZE] = {
    { 4200, 100 }, { 4170, 97  }, { 4140, 94  }, { 4120, 91  },
    { 4100, 88  }, { 4080, 85  }, { 4060, 82  }, { 4040, 79  },
    { 4020, 76  }, { 4000, 72  }, { 3950, 65  }, { 3900, 55  },
    { 3850, 46  }, { 3800, 38  }, { 3750, 30  }, { 3700, 22  },
    { 3650, 15  }, { 3600, 10  }, { 3550, 7   }, { 3500, 5   },
    { 3400, 3   }, { 3200, 1   }, { 2500, 0   }
};

static inline uint8_t VoltToSOC(uint16_t voltage_mv)
{
    int i;
    if (voltage_mv >= soc_table[0].voltage_mv) return 100;
    if (voltage_mv <= soc_table[SOC_TABLE_SIZE - 1].voltage_mv) return 0;
    for (i = 0; i < SOC_TABLE_SIZE - 1; i++) {
        uint16_t v_high = soc_table[i].voltage_mv;
        uint16_t v_low  = soc_table[i + 1].voltage_mv;
        if (voltage_mv <= v_high && voltage_mv >= v_low) {
            int32_t soc_diff = (int32_t)soc_table[i].soc - soc_table[i + 1].soc;
            int32_t v_diff   = (int32_t)v_high - v_low;
            int32_t offset   = (int32_t)voltage_mv - v_low;
            return soc_table[i + 1].soc + (uint8_t)((soc_diff * offset) / v_diff);
        }
    }
    return 0;
}

#endif
