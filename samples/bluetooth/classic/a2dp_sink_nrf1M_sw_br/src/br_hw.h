/*
 * SoC abstraction for the software BR/EDR link controller.
 *
 * Keeps every nRF52840 / nRF54L15 difference in one place so br_ll.c can stay a
 * single code path. Modelled on nrf/subsys/esb/esb_peripherals.h.
 */
#ifndef BR_HW_H_
#define BR_HW_H_

#include <nrfx.h>
#include <hal/nrf_radio.h>
#include <hal/nrf_timer.h>

#if defined(CONFIG_SOC_SERIES_NRF54L)

/* RADIO has several interrupt lines; INTENSET00 carries the events we use. */
#define BR_RADIO_IRQ     RADIO_0_IRQn
/* TIMER10 shares the radio power domain with RADIO and DPPIC10, so none of the
 * PPI connections has to cross a domain (no PPIB bridging). Base clock 32 MHz,
 * 8 CC channels, 32 bit.
 */
#define BR_TIMER_INST_NO 10

/* nRF54L has no SHORTS.END_DISABLE. For the non-coded 1 Mbit PHY used here
 * PHYEND is equivalent to END, so interrupt *and* short both use PHYEND -- they
 * must not be mixed, the firing order between the two is not guaranteed.
 */
#define BR_RADIO_EVENT_END         NRF_RADIO_EVENT_PHYEND
#define BR_RADIO_SHORT_END_DISABLE NRF_RADIO_SHORT_PHYEND_DISABLE_MASK
#define BR_RADIO_SHORT_END_START   NRF_RADIO_SHORT_PHYEND_START_MASK
#define BR_RADIO_INT_END_MASK      NRF_RADIO_INT_PHYEND_MASK

#else /* nRF52840 */

#define BR_RADIO_IRQ     RADIO_IRQn
#define BR_TIMER_INST_NO 4

#define BR_RADIO_EVENT_END         NRF_RADIO_EVENT_END
#define BR_RADIO_SHORT_END_DISABLE NRF_RADIO_SHORT_END_DISABLE_MASK
#define BR_RADIO_SHORT_END_START   NRF_RADIO_SHORT_END_START_MASK
#define BR_RADIO_INT_END_MASK      NRF_RADIO_INT_END_MASK

#endif

#define BR_TMR       NRFX_CONCAT_2(NRF_TIMER, BR_TIMER_INST_NO)
#define BR_TIMER_IRQ NRFX_CONCAT_3(TIMER, BR_TIMER_INST_NO, _IRQn)

/* 1 MHz tick on both SoCs: nRF52840 TIMER4 is 16 MHz based, nRF54L15 TIMER10 is
 * 32 MHz based, so the prescaler differs and must be derived, never hardcoded.
 * Keeping 1 MHz lets both platforms share every timing constant below.
 */
#define BR_TIMER_HZ        1000000UL
#define BR_TIMER_PRESCALER NRF_TIMER_PRESCALER_CALCULATE(NRF_TIMER_BASE_FREQUENCY_GET(BR_TMR), \
							 BR_TIMER_HZ)

/* ---- timing calibration (microseconds) ----
 *
 * Only (RX_ADDR_OFS_US + TX_RAMP_US) matters for the response instant: our first
 * bit lands at t_addr - RX_ADDR_OFS_US + 625 - TX_RAMP_US + B, while the peer
 * expects (t_addr - A) + 625, so the error is (A - a) + (B - b). How the total is
 * split between the two constants is irrelevant. br_ll's ll.trim is the runtime
 * knob for that sum.
 */
#if defined(CONFIG_SOC_SERIES_NRF54L)
/* TODO(P4): measure on nRF54L15. Starting points: ESB uses 40 us for the fast
 * TX ramp-up on both families; RX_ADDR_OFS starts from the nRF52840 value.
 */
#define RX_ADDR_OFS_US 53
#define TX_RAMP_US     40
#define RX_RAMP_US     40
#define RX_GUARD_US    40 /* widened for first-light; tighten once converged */
#else
#define RX_ADDR_OFS_US 53 /* start of packet -> ADDRESS event */
#define TX_RAMP_US     49 /* TXEN -> first bit on air, calibrated (nominal 41) */
#define RX_RAMP_US     41
#define RX_GUARD_US    25
#endif

/* nRF54L anomaly 24: a DPPI channel driven by TIMER EVENTS_COMPARE is lost when
 * the CC *value* is 1 (not the channel index). Our timer free-runs 32 bit and CC
 * holds absolute timestamps, so one slot every 2^32 us (~71.6 min) would hit it
 * and silently drop a TXEN/RXEN. 1 us of skew is far below the calibration
 * resolution, so just never write 1.
 */
static inline uint32_t br_cc_guard(uint32_t t)
{
	return (t == 1U) ? 2U : t;
}

#endif /* BR_HW_H_ */
