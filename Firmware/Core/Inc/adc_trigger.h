// The injected trigger as written in ADC_JSQR.
//
// LL_ADC_INJ_GetTriggerSource is not used: in this HAL (stm32h7xx_ll_adc.h)
// ADC_INJ_TRIG_EXTEN_BITOFFSET_POS is 6 while JEXTEN sits at bit 7
// (ADC_JSQR_JEXTEN_Pos), so with a falling edge the getter returns 0. Seen on
// the robot: the run start refused every time with JSQR holding
// the right source and edge. The fields are compared directly instead.
#ifndef HUIYA_CORE_INC_ADC_TRIGGER_H_
#define HUIYA_CORE_INC_ADC_TRIGGER_H_
#include <stdbool.h>
#include <stdint.h>

// Include after main.h (the board or the host mock), which defines ADC_TypeDef.

// True when JEXTSEL selects `trigger` (an LL_ADC_INJ_TRIG_EXT_* value) and
// JEXTEN holds `edge` (an LL_ADC_INJ_TRIG_EXT_RISING/FALLING value).
static inline bool AdcInjTriggerIs(const ADC_TypeDef* adc, uint32_t trigger,
                                   uint32_t edge) {
  const uint32_t jsqr = adc->JSQR;
  return (jsqr & ADC_JSQR_JEXTSEL) == (trigger & ADC_JSQR_JEXTSEL) &&
         (jsqr & ADC_JSQR_JEXTEN) == edge;
}
#endif  // HUIYA_CORE_INC_ADC_TRIGGER_H_
