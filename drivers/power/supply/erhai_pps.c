// SPDX-License-Identifier: GPL-2.0-only
// PPS negotiation/limit logic ported to Linux from the Android charger_pd
// PPS handling in vendor/oplus/kernel/charger/,
// in
//   github.com/OnePlusOSS/android_kernel_modules_and_devicetree_oneplus_sm8750
//   commit e888579 (OnePlus OPD2415_15.0.1.701(EX01))
// which has license GPL-2.0-only
//   (Copyright (C) 2020-2022 Oplus. All rights reserved.)
//
/*
 * erhai_pps.c — ADSP PPS fast-charge host engine (PD/PPS-only bricks).
 *
 * The SC8547A driver owns the proprietary serial (S)VOOC ladder (genuine
 * OnePlus bricks).  PD/PPS-only chargers (3rd-party bricks Android labels
 * "SuperVOOC", e.g. a 100 W Anker) never speak serial VOOC; Android fast-
 * charges them by renegotiating a PPS APDO through the ADSP charger_pd
 * firmware that is also alive on our boot, raising VBUS to ~8.4 V so the
 * PMIC buck converts (8.4 V x 2 A ≈ 17-19 W -> 4.1 V x ~4.4 A pack), then
 * granting the pack demand through the battery-psy profile props.
 *
 * That negotiation is just battery_charger property writes on the pmic_glink
 * edge this file already shares with erhai_otg_glink (v2 usb_property_id /
 * battery_property_id from oplus_hal_adsp.h):
 *
 *	USB (opcode 0x33):  49 USB_PPS_VOOCPHY_ENABLE, 34 USB_SET_PPS_VOLT mV,
 *		35 USB_SET_PPS_CURR mA, 5 USB_INPUT_CURR_LIMIT uA,
 *		39 USB_PPS_MOS_CTRL, 40 USB_PPS_CP_MODE_INIT
 *	Battery (opcode 0x31): 46 BATT_AP_FASTCHG_ALLOW, 10 BATT_CHG_CTRL_LIM uA
 *		(FCC / pack demand), 24 BATT_CHG_EN
 *
 * Live-proven subset (2026-09-23, 100 W Anker): 49/34/35/5 -> VBUS 4.8->8.4 V,
 * pack 1.0->3.6 A when the ADSP is fresh; the battery-psy props are the
 * profile gate Android's engine also drives (the total handshake).  This
 * module automates the whole sequence behind a guarded state machine so a
 * failure always falls back to the ordinary 5 V contract.
 *
 * Design / safety:
 *  - engages ONLY for PD_PPS adapters (ADSP USB_REAL_TYPE == 8) with PPS
 *    support (USB_GET_PPS_TYPE == 1) and NO serial VOOC active
 *    (USB_VOOC_FAST_CHG_TYPE below pps_vooc_min AND sc8547a not delivering) —
 *    the genuine OnePlus brick keeps its existing serial-SVOOC path,
 *  - starts PPS only after a debounce long enough for the serial ladder to
 *    decline (pps_identify_ms), so a slow-starting genuine brick wins,
 *  - steps VBUS up in pps_volt_step_mv increments (vendor order), servos the
 *    PPS current, tapers at vbat/pSoC limits and ALWAYS reverts to the 5 V
 *    contract on exit/detach/abnormal,
 *  - module params mirror the sc8547a driver style; every state crossing and
 *    exit reason is logged; counters/substates behind debugfs.
 *
 * No DT change.  Built as a separate module so shipping/removing it does not
 * touch the OTG/SC8547 drivers.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>			/* simple_write_to_buffer() */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/jiffies.h>
#include <linux/workqueue.h>
#include <linux/suspend.h>
#include <linux/wait.h>

#include "erhai_otg_glink.h"
#include "sc8547a.h"

#define CREATE_TRACE_POINTS
#include "erhai_pps_trace.h"

/* sc8547a PPS-CP API (see drivers/power/supply/sc8547a.c) — the 2:1 charge-pump
 * entry points this engine drives when the chip window is reachable.  Resolved
 * lazily via symbol_get() exactly like pps_sc_delivering(): this module must
 * load (and degrade to the buck path) even when the sc8547a module is absent. */
struct erhai_pps_sc_api {
	int	(*snapshot)(int *vbus_mv, int *vbat_mv, int *ibus_ma);
	bool	(*cp_engaged)(void);
	int	(*cp_engage)(int *need_mv);
	int	(*cp_feed)(int *vbus_mv, int *vbat_mv);
	int	(*cp_disengage)(void);
};

static const struct erhai_pps_sc_api *pps_sc_cp_get(void)
{
	static struct erhai_pps_sc_api api;

	if (!api.snapshot) {
		api.snapshot = (void *)symbol_get(sc8547a_pps_snapshot);
		api.cp_engaged = (void *)symbol_get(sc8547a_pps_cp_engaged);
		api.cp_engage = (void *)symbol_get(sc8547a_pps_cp_engage);
		api.cp_feed = (void *)symbol_get(sc8547a_pps_cp_feed);
		api.cp_disengage = (void *)symbol_get(sc8547a_pps_cp_disengage);
		if (!api.snapshot || !api.cp_engaged || !api.cp_engage ||
		    !api.cp_feed || !api.cp_disengage) {
			/* Only put back what was taken: symbol_put() on a symbol
			 * that was never resolved BUGs at __symbol_put()
			 * (kernel/module/main.c) with an RCU read lock held and
			 * IRQs disabled, which wedges the boot of every pad whose
			 * charge pump does not export these (cps8601 builds, or
			 * any boot where the module is not loaded yet — e.g. the
			 * initramfs, where only the builtin half is present).
			 * The cache stays empty, so a later call retries once the
			 * module appears, exactly like pps_slave_get() below. */
			if (api.snapshot)
				symbol_put(sc8547a_pps_snapshot);
			if (api.cp_engaged)
				symbol_put(sc8547a_pps_cp_engaged);
			if (api.cp_engage)
				symbol_put(sc8547a_pps_cp_engage);
			if (api.cp_feed)
				symbol_put(sc8547a_pps_cp_feed);
			if (api.cp_disengage)
				symbol_put(sc8547a_pps_cp_disengage);
			memset(&api, 0, sizeof(api));
			return NULL;
		}
	}
	return api.snapshot ? &api : NULL;
}

/* returns true while the CP is engaged AND the API is reachable */
static bool pps_cp_is_engaged(void)
{
	const struct erhai_pps_sc_api *a = pps_sc_cp_get();

	return a && a->cp_engaged();
}

static int pps_cp_drop(void)
{
	const struct erhai_pps_sc_api *a = pps_sc_cp_get();

	if (a && a->cp_engaged())
		return a->cp_disengage();
	return 0;
}

/* ---- ADSP v2 property ids (oplus_hal_adsp.h), our subset ---- */
/* usb_property_id (BC_USB_PROPERTY_* / opcode 0x32,0x33) */
#define PPS_PROP_USB_INPUT_CURR_LIMIT	5
#define PPS_PROP_USB_ADAP_TYPE		7
#define PPS_PROP_USB_REAL_TYPE		11
#define PPS_PROP_USB_VOOC_FAST_CHG_TYPE	26
#define PPS_PROP_USB_GET_PPS_TYPE	32
#define PPS_PROP_USB_GET_PPS_STATUS	33
#define PPS_PROP_USB_SET_PPS_VOLT	34
#define PPS_PROP_USB_SET_PPS_CURR	35
#define PPS_PROP_USB_GET_PPS_MAX_CURR	36
#define PPS_PROP_USB_PPS_MOS_CTRL	39
#define PPS_PROP_USB_PPS_CP_MODE_INIT	40
#define PPS_PROP_USB_PPS_VOOCPHY_ENABLE	49
/* battery_property_id (BC_BATTERY_PROPERTY_* / opcode 0x30,0x31) */
#define PPS_PROP_BATT_CHG_CTRL_LIM	10
#define PPS_PROP_BATT_TEMP		12
#define PPS_PROP_BATT_CHG_EN		24
#define PPS_PROP_BATT_AP_FASTCHG_ALLOW	46
/* ADSP battery GET subset (battmgr ids, mirror erhai_otg_glink.c) */
#define PPS_PROP_BATT_STATUS		0
#define PPS_PROP_BATT_CAPACITY		4
#define PPS_PROP_BATT_VOLT_NOW		7
#define PPS_PROP_BATT_CURR_NOW		9

#define PPS_USB_TYPE_PD		6	/* POWER_SUPPLY_USB_TYPE_PD */
#define PPS_USB_TYPE_PD_PPS		8	/* POWER_SUPPLY_USB_TYPE_PD_PPS */

/* battery_property_id BATT_SET_PDO: fixed-PDO voltage request in mV (vendor
 * oplus_chg_8350_set_pd_config() accepts 5000/9000/12000) */
#define PPS_PROP_BATT_SET_PDO		25
#define PPS_PD_FIXED_5V_MV		5000
#define PPS_PD_FIXED_9V_MV		9000
#define PPS_PD_SRC_PDOS			7	/* PPS_PDO_MAX */

/* USB_INPUT_CURR_LIMIT "unsuspend": no limit from the host (vendor
 * oplus_hal_adsp.c:6294 writes this to release WIRED_CHARGE_SUSPEND) */
#define PPS_ICL_UNSUSPEND		0xFFFFFFFF

#define PPS_USB_OP_GET			0x32
#define PPS_USB_OP_SET			0x33
#define PPS_BATT_OP_GET			0x30
#define PPS_BATT_OP_SET			0x31


/* ---- module parameters (sc8547a-style knobs) ---- */
static bool pps_enable = true;
module_param(pps_enable, bool, 0644);
MODULE_PARM_DESC(pps_enable, "master kill switch for the PPS fast-charge engine");

static unsigned int pps_poll_ms = 2000;
module_param(pps_poll_ms, uint, 0644);
MODULE_PARM_DESC(pps_poll_ms, "engine poll period (ms)");

static unsigned int pps_identify_ms = 10000;
module_param(pps_identify_ms, uint, 0644);
MODULE_PARM_DESC(pps_identify_ms,
		 "wait for the serial-VOOC ladder to decline before PPS engages (ms)");

static unsigned int pps_start_volt_mv = 5500;
module_param(pps_start_volt_mv, uint, 0644);
MODULE_PARM_DESC(pps_start_volt_mv,
		 "legacy PPS entry VBUS (mV) - entry now writes the TARGET directly (validated "
		 "2026-09-24: the ADSP latches the PPS APDO range to the first 34 write, so a "
		 "5.5 V seed + step-ramp caps VBUS at ~6.6 V); kept as the ramp liveness floor");

static unsigned int pps_target_volt_mv = 8400;
module_param(pps_target_volt_mv, uint, 0644);
MODULE_PARM_DESC(pps_target_volt_mv,
		 "PPS target VBUS (mV) - Android measures 8.4-8.6 V with the 100 W Anker");

static unsigned int pps_max_volt_mv = 8900;
module_param(pps_max_volt_mv, uint, 0644);
MODULE_PARM_DESC(pps_max_volt_mv, "hard PPS VBUS ceiling (mV)");

static unsigned int pps_volt_step_mv = 400;
module_param(pps_volt_step_mv, uint, 0644);
MODULE_PARM_DESC(pps_volt_step_mv, "VBUS ramp step (mV) per poll");

static unsigned int pps_start_curr_ma = 1000;
module_param(pps_start_curr_ma, uint, 0644);
MODULE_PARM_DESC(pps_start_curr_ma, "PPS entry current (mA)");

static unsigned int pps_target_curr_ma = 5000;
module_param(pps_target_curr_ma, uint, 0644);
MODULE_PARM_DESC(pps_target_curr_ma,
		 "PPS input current target (mA), capped per plug by the adapter's own PPS max "
		 "current - lab-validated 5000 through both pumps (~50 W, 32-33 C)");

static unsigned int pps_max_curr_ma = 5000;
module_param(pps_max_curr_ma, uint, 0644);
MODULE_PARM_DESC(pps_max_curr_ma, "hard PPS input current ceiling (mA)");

static unsigned int pps_cable_safe_ma = 3000;
module_param(pps_cable_safe_ma, uint, 0644);
MODULE_PARM_DESC(pps_cable_safe_ma,
		 "PPS current cap when the adapter does not report its PPS max current (mA); "
		 "a source offers more than 3 A only over a 5 A e-marked cable");

static unsigned int pps_iclim_ma = 3000;
module_param(pps_iclim_ma, uint, 0644);
MODULE_PARM_DESC(pps_iclim_ma,
		 "USB_INPUT_CURR_LIMIT written on PPS entry (mA); the ADSP honours 3000 when "
		 "the battery demand is granted (validated 2026-09-24)");

static unsigned int pps_fcc_ma = 4400;
module_param(pps_fcc_ma, uint, 0644);
MODULE_PARM_DESC(pps_fcc_ma,
		 "pack charge demand granted via BATT_CHG_CTRL_LIM (mA); Android draws ~4.4 A at 2 A/8.4 V in");

static unsigned int pps_soc_stop = 80;
module_param(pps_soc_stop, uint, 0644);
MODULE_PARM_DESC(pps_soc_stop, "exit PPS at this pSoC (%)");

/* Opt-in only for a supervised diagnostic build. Never a charging policy. */
static bool pps_diag_pdo_after_stop;
module_param(pps_diag_pdo_after_stop, bool, 0600);
MODULE_PARM_DESC(pps_diag_pdo_after_stop,
		 "one diagnostic PDO read after verified SOC-stop cleanup (default off)");

static unsigned int pps_soc_restart = 75;
module_param(pps_soc_restart, uint, 0644);
MODULE_PARM_DESC(pps_soc_restart,
		 "below this pSoC a stopped PPS session may resume (%)");

static unsigned int pps_vbat_max_mv = 4490;
module_param(pps_vbat_max_mv, uint, 0644);
MODULE_PARM_DESC(pps_vbat_max_mv, "taper/exit at this pack voltage (mV)");

static unsigned int pps_vbat_min_mv = 3300;
module_param(pps_vbat_min_mv, uint, 0644);
MODULE_PARM_DESC(pps_vbat_min_mv, "abort below this pack voltage (mV)");

static unsigned int pps_vbus_collapse_mv = 3800;
module_param(pps_vbus_collapse_mv, uint, 0644);
MODULE_PARM_DESC(pps_vbus_collapse_mv,
		 "VBUS below this while targeting >5 V means a bad cable/adapter -> exit (mV)");

static int pps_temp_min_c = -5;
module_param(pps_temp_min_c, int, 0644);
MODULE_PARM_DESC(pps_temp_min_c, "PPS pack temp floor (C)");

static int pps_temp_max_c = 45;
module_param(pps_temp_max_c, int, 0644);
MODULE_PARM_DESC(pps_temp_max_c, "PPS pack temp ceiling (C)");

static unsigned int pps_vooc_min = 2;
module_param(pps_vooc_min, uint, 0644);
MODULE_PARM_DESC(pps_vooc_min,
		 "ADSP USB_VOOC_FAST_CHG_TYPE at or above this means serial VOOC owns the plug; never engage PPS");

static unsigned int pps_stall_polls = 15;
module_param(pps_stall_polls, uint, 0644);
MODULE_PARM_DESC(pps_stall_polls,
		 "consecutive polls with ~no pack current at >7 V VBUS before exiting (0 = never)");

static bool pps_cp_init = true;
module_param(pps_cp_init, bool, 0644);
MODULE_PARM_DESC(pps_cp_init,
		 "also write USB_PPS_CP_MODE_INIT(40)=1 + USB_PPS_MOS_CTRL(39)=1 on entry (vendor PHY init)");

/* ---- fixed 9 V PD for plain PD (non-PPS, non-VOOC) sources ---- */
static bool pps_pd9v_enable = true;
module_param(pps_pd9v_enable, bool, 0644);
MODULE_PARM_DESC(pps_pd9v_enable,
		 "ask a plain PD source for its 9 V fixed PDO once the serial ladder has declined "
		 "(Android's set_pd_config); without it such a brick stays on 5 V x 2 A");

static unsigned int pps_pd9v_icl_ma = 2000;
module_param(pps_pd9v_icl_ma, uint, 0644);
MODULE_PARM_DESC(pps_pd9v_icl_ma,
		 "input limit at 9 V (mA), lowered to the source's 9 V PDO current; 2000 is the "
		 "vendor PD strategy (pd_strategy_data) below 41 C shell");

/* ---- SC8547A charge-pump 2:1 (CP direct-charge from the PPS bus) ---- */
static bool pps_cp_enable = true;
module_param(pps_cp_enable, bool, 0644);
MODULE_PARM_DESC(pps_cp_enable,
		 "drive the SC8547A charge pump 2:1 from the PPS bus when the chip window is reachable "
		 "(b5; owner-testing).  Disable = pure buck path (b4 behaviour).");

static bool pps_cp_buck_suspend = true;
module_param(pps_cp_buck_suspend, bool, 0644);
MODULE_PARM_DESC(pps_cp_buck_suspend,
		 "suspend the buck (USB_INPUT_CURR_LIMIT 0) while the pump runs, as the vendor does "
		 "(WIRED_CHARGE_SUSPEND); any pump stop resumes it in the same poll");

static unsigned int pps_cp_entry_margin_mv = 450;
module_param(pps_cp_entry_margin_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_entry_margin_mv,
		 "pump entry: request 2*vbat + this before engaging (mV; vendor +450)");

static unsigned int pps_cp_lift_ms = 5000;
module_param(pps_cp_lift_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_lift_ms,
		 "time allowed for the pump to engage after the entry request, buck suspended (ms)");

static unsigned int pps_cp_rearm_ms = 10000;
module_param(pps_cp_rearm_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_rearm_ms, "hold-off after a pump drop or a failed entry (ms)");

static unsigned int pps_cp_rearm_max = 5;
module_param(pps_cp_rearm_max, uint, 0644);
MODULE_PARM_DESC(pps_cp_rearm_max,
		 "pump attempts per plug-in, refilled after pps_cp_rearm_refill_ms of steady pumping; "
		 "then buck path for the rest of the plug-in");

static unsigned int pps_cp_rearm_refill_ms = 60000;
module_param(pps_cp_rearm_refill_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_rearm_refill_ms,
		 "a pump that has run this long refills the per-plug attempt budget (ms; 0 = never), "
		 "so isolated adapter sags over a long charge do not end fast charging");

static unsigned int pps_cp_vstep_mv = 40;
module_param(pps_cp_vstep_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_vstep_mv, "pump ibus servo: PPS voltage step (mV) per poll (vendor 40)");

static unsigned int pps_cp_vstep_over_mv = 100;
module_param(pps_cp_vstep_over_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_vstep_over_mv,
		 "pump ibus servo: step down (mV) when ibus is over target + 500 mA (vendor 100)");

static unsigned int pps_cp_ibus_band_ma = 100;
module_param(pps_cp_ibus_band_ma, uint, 0644);
MODULE_PARM_DESC(pps_cp_ibus_band_ma, "pump ibus servo: deadband around the target (mA; vendor 100)");

static unsigned int pps_cp_diff_max_mv = 650;
module_param(pps_cp_diff_max_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_diff_max_mv,
		 "never step VBUS up while vbus - 2*vbat at the chip is at or above this (mV; "
		 "the pump drops at 700)");

static unsigned int pps_cp_ibat_max_ma = 11400;
module_param(pps_cp_ibat_max_ma, uint, 0644);
MODULE_PARM_DESC(pps_cp_ibat_max_ma,
		 "pump ibus servo: step VBUS down while the pack takes more than this (mA; "
		 "vendor pps_ibat_over 11400 at 55 W)");

static unsigned int pps_cp_min_ibus_ma = 300;
module_param(pps_cp_min_ibus_ma, uint, 0644);
MODULE_PARM_DESC(pps_cp_min_ibus_ma,
		 "engaged pump carrying less than this for 4 polls (after pps_cp_settle_ms) is "
		 "released to the buck (mA; vendor 300)");

static unsigned int pps_cp_settle_ms = 2000;
module_param(pps_cp_settle_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_settle_ms, "grace after an engage before the low-ibus check (ms)");

static bool pps_cp_slave_enable = true;
module_param(pps_cp_slave_enable, bool, 0644);
MODULE_PARM_DESC(pps_cp_slave_enable,
		 "close the second SC8547A in parallel under load, as the vendor's virtual_cp does");

static unsigned int pps_cp_slave_engage_ma = 1500;
module_param(pps_cp_slave_engage_ma, uint, 0644);
MODULE_PARM_DESC(pps_cp_slave_engage_ma,
		 "close the second pump once the first carries this much bus current (mA; VOOC path 1500)");

static unsigned int pps_cp_slave_min_diff_mv = 200;
module_param(pps_cp_slave_min_diff_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_slave_min_diff_mv,
		 "close the second pump only once vbus - 2*vbat is at least this (mV): closing it at "
		 "a thin diff sags the bus under the first pump's floor (lab: 6 of 16 closes "
		 "under 180 mV dropped both pumps, 0 of 6 at 180 mV or more)");

static unsigned int pps_cp_slave_drop_ma = 1200;
module_param(pps_cp_slave_drop_ma, uint, 0644);
MODULE_PARM_DESC(pps_cp_slave_drop_ma,
		 "drop the second pump when both together carry less than this (mA; VOOC path 1200)");

static unsigned int pps_cp_slave_settle_ms = 4000;
module_param(pps_cp_slave_settle_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_slave_settle_ms,
		 "never judge the second pump inside this window after closing it (ms; VOOC path 4000)");

static unsigned int pps_cp_slave_drop_ticks = 3;
module_param(pps_cp_slave_drop_ticks, uint, 0644);
MODULE_PARM_DESC(pps_cp_slave_drop_ticks,
		 "consecutive low or unlatched polls before dropping the second pump (VOOC path 3)");

static unsigned int pps_cp_max_volt_mv = 10500;
module_param(pps_cp_max_volt_mv, uint, 0644);
MODULE_PARM_DESC(pps_cp_max_volt_mv,
		 "pump PPS VBUS request ceiling (mV; vendor 11000 - 500). The cable drop keeps the "
		 "engaged chip under its 10 V VBUS_OVP (lab: 9.32 V max at 4.85 A), and "
		 "pps_cp_diff_max_mv stops step-ups near the pump window");

static unsigned int pps_cp_feed_ms = 300;
module_param(pps_cp_feed_ms, uint, 0644);
MODULE_PARM_DESC(pps_cp_feed_ms,
		 "engine poll period (ms) while the CP is engaged - must stay under the "
		 "SC8547A 1000 ms REG_09 watchdog window");

static unsigned int pps_log_ticks = 60;
module_param(pps_log_ticks, uint, 0644);
MODULE_PARM_DESC(pps_log_ticks,
		 "log this many charging ticks per session to dmesg (default 60 = ~2 minutes at 2000 ms)");

static bool pps_voocphy_enable = true;
module_param(pps_voocphy_enable, bool, 0644);
MODULE_PARM_DESC(pps_voocphy_enable,
		 "value written to USB_PPS_VOOCPHY_ENABLE(49) on PPS entry (default 1 = vendor order; lab experiment 2b sets 0)");

/* ---- state machine ---- */
enum pps_state {
	PPS_IDLE = 0,		/* nothing attached / not a PPS adapter */
	PPS_ARMED,		/* PD_PPS seen; waiting for serial ladder to decline */
	PPS_NEGOTIATE,		/* writing profile gate + PPS props */
	PPS_RAMP,		/* stepping VBUS up toward the target */
	PPS_CHARGING,		/* servoing PPS current against vbat/pSoC */
	PPS_TAPER,		/* near CV: reducing current before exit */
	PPS_EXIT,		/* reverting to the 5 V contract */
	PPS_LAST_STATE,
};

static const char *const pps_state_names[PPS_LAST_STATE] = {
	[PPS_IDLE]	= "idle",
	[PPS_ARMED]	= "armed",
	[PPS_NEGOTIATE]	= "negotiate",
	[PPS_RAMP]	= "ramp",
	[PPS_CHARGING]	= "charging",
	[PPS_TAPER]	= "taper",
	[PPS_EXIT]	= "exit",
};

/* exit reasons (also the log tag) */
#define PPS_EXIT_REASON_DETACH		"detach"
#define PPS_EXIT_REASON_NOT_PPS		"not-a-pps-adapter"
#define PPS_EXIT_REASON_VOOC_ENGAGED	"serial-vooc-engaged"
#define PPS_EXIT_REASON_SOC		"soc-limit"
#define PPS_EXIT_REASON_VBAT_MAX	"vbat-cv"
#define PPS_EXIT_REASON_VBAT_MIN	"vbat-low"
#define PPS_EXIT_REASON_TEMP		"temp-out-of-window"
#define PPS_EXIT_REASON_COLLAPSE	"vbus-collapse"
#define PPS_EXIT_REASON_STALL		"pack-stall"
#define PPS_EXIT_REASON_SET_FAIL	"prop-set-failed"
#define PPS_EXIT_REASON_RAMP_TIMEOUT	"vbus-not-rising"
#define PPS_EXIT_REASON_FORCED		"forced"
#define PPS_EXIT_REASON_SLEEP		"suspend-handoff"

/* Low bits encode phase; high bits tag a serialized PM attempt. */
#define PPS_SLEEP_PHASE_BITS 3
#define PPS_SLEEP_PHASE_MASK ((1ULL << PPS_SLEEP_PHASE_BITS) - 1)
#define PPS_SLEEP_BUDGET_MS 250
enum pps_sleep_phase {
	PPS_SLEEP_OPEN, PPS_SLEEP_REQUESTED, PPS_SLEEP_READY,
	PPS_SLEEP_CLAIMED, PPS_SLEEP_BLOCKED,
};

struct erhai_pps {
	struct delayed_work	work;
	struct dentry		*debugfs;
	bool			stopping;
	atomic64_t		sleep_gate;
	unsigned long		sleep_deadline;
	wait_queue_head_t	sleep_wait;
	struct notifier_block	pm_nb;

	enum pps_state		state;
	const char		*last_reason;
	unsigned long		state_since;	/* jiffies state was entered */
	unsigned long		armed_since;
	unsigned long		ramp_since;
	unsigned int		stall_count;
	bool			plug_logged;	/* adapter line printed for this plug */
	unsigned long		plug_since;	/* jiffies the plug was first seen */
	/* fixed 9 V PD: 0 not tried, 1 at 9 V, -1 done for this plug (5 V) */
	int			pd9v;
	bool			pd9v_reserved;
	bool			post_pps_soc_stop;
		bool			pd9v_system_only;
	u8			pd9v_attempted_modes;
	u64			pd9v_epoch;
	unsigned long		pd9v_deadline;
	unsigned int		pd9v_transition_ma;
	unsigned int		pd9v_pdo_index;
	unsigned int		pd9v_five_ma;
	int			pd9v_saved_icl;
	unsigned long		pd9v_restore_stamp;
	unsigned long		pd9v_request_stamp;
	unsigned long		pd9v_last_stamp;
	unsigned int		pd9v_confirm_samples;
	unsigned int		pd9v_user_ma;
	unsigned int		pd9v_restore_attempts;
	bool			pd_role_gen_valid;
	unsigned int		pd_role_gen;
	unsigned int		pd_attempt_gen;
	unsigned long		pd_role_since;
	unsigned int		pd9v_safe_samples;
	bool			pd9v_restore_ack;
	bool			pdo_diag_done;
	bool			session_epoch_valid;
	u64			session_epoch;
	unsigned int		pd9v_icl_ma;

	/* what we last commanded / observed */
	unsigned int		set_volt_mv;
	unsigned int		set_curr_ma;
	unsigned int		target_curr_ma;
	int			vbus_mv;
	int			vbat_mv;
	int			ibat_ma;
	int			soc;
	int			temp_c;

	/* stats */
	u64			sessions;
	u32			entries;
	unsigned int		exits;
	unsigned long		charg_ticks;
	unsigned int		cp_engages;
	unsigned int		cp_drops;

	/* pump controller (c3) */
	bool			host_charge_owned; /* latched before the first PPS write */
	bool			buck_off;	/* ICL 0 written for the pump */
	bool			adc_held;	/* sc8547a ADC held on for the session */
	unsigned long		cp_lift_since;	/* entry request sent (0 = not lifting) */
	unsigned long		cp_holdoff_until;
	unsigned long		cp_engaged_since;
	unsigned int		cp_low_cnt;	/* consecutive low-ibus polls */
	unsigned long		cp_fed_at;	/* last successful feed */
	bool			inhibit_held;	/* policy inhibit seen this session */
	unsigned long		slave_since;	/* second pump closed (0 = open) */
	unsigned long		slave_retry_at;	/* no new close before this */
	unsigned int		slave_low_cnt;
	unsigned int		cp_rearms;	/* pump attempts this plug */
};

static struct erhai_pps *g_pps;
static DEFINE_MUTEX(pps_lock);

static void pps_enter(struct erhai_pps *p, enum pps_state st, const char *why);
static int pps_pd9v_pdo_ma(void);
static int pps_charge_epoch(u64 *epoch);

/* optional serial-VOOC gate (sc8547a module) */
static bool pps_sc_delivering(void)
{
	static bool (*fn)(void);
	bool delivering = false;

	if (!fn) {
		fn = (bool (*)(void))symbol_get(sc8547a_fastchg_delivering);
		if (fn)
			pr_debug("erhai_pps: sc8547a delivering() gate linked\n");
	}
	if (fn)
		delivering = fn();

	return delivering;
}

/* optional "serial ladder still identifying/delivering" gate (sc8547a module) —
 * the engine must not capture the connector while the ladder is mid-identify
 * (2026-09-25): a genuine SuperVOOC brick identifies in its 5 V window and is
 * only lost when the engine's debounce laps it and lifts VBUS to PPS first. */
static bool pps_sc_identifying(void)
{
	static bool (*fn)(void);
	bool identifying = false;

	if (!fn) {
		fn = (bool (*)(void))symbol_get(sc8547a_fastchg_identifying);
		if (fn)
			pr_debug("erhai_pps: sc8547a identifying() gate linked\n");
	}
	if (fn)
		identifying = fn();

	return identifying;
}

/* optional raw REG_06/REG_07 read for the trace (sc8547a module) */
static int pps_sc_regs(u8 *r06, u8 *r07)
{
	static int (*fn)(u8 *r06, u8 *r07);

	if (!fn)
		fn = (int (*)(u8 *, u8 *))symbol_get(sc8547a_pps_regs);
	return fn ? fn(r06, r07) : -ENODEV;
}

/* optional "keep the pump ADC on for the session" (sc8547a module) */
/* optional second pump (sc8547a module); NULL on a single-CP build */
struct erhai_pps_slave_api {
	int	(*engage)(void);
	int	(*disengage)(void);
	bool	(*state)(int *ibus_ma);
};

static const struct erhai_pps_slave_api *pps_slave_get(void)
{
	static struct erhai_pps_slave_api api;

	if (!api.engage) {
		api.engage = (void *)symbol_get(sc8547a_pps_slave_engage);
		api.disengage = (void *)symbol_get(sc8547a_pps_slave_disengage);
		api.state = (void *)symbol_get(sc8547a_pps_slave_state);
		if (!api.engage || !api.disengage || !api.state) {
			if (api.engage)
				symbol_put(sc8547a_pps_slave_engage);
			if (api.disengage)
				symbol_put(sc8547a_pps_slave_disengage);
			if (api.state)
				symbol_put(sc8547a_pps_slave_state);
			memset(&api, 0, sizeof(api));
			return NULL;
		}
	}
	return &api;
}

static void pps_sc_adc_hold(bool on)
{
	static void (*fn)(bool on);

	if (!fn)
		fn = (void (*)(bool))symbol_get(sc8547a_pps_adc_hold);
	if (fn)
		fn(on);
}

/* ---- ADSP prop helpers ---- */
static int pps_usb_get(u32 prop)
{
	return erhai_otg_adsp_prop_get(PPS_USB_OP_GET, prop);
}

static int pps_usb_set(u32 prop, u32 value)
{
	return erhai_otg_adsp_prop_set(PPS_USB_OP_SET, prop, value);
}

static int pps_batt_set(u32 prop, u32 value)
{
	return erhai_otg_adsp_prop_set(PPS_BATT_OP_SET, prop, value);
}

static void pps_prop_err(struct erhai_pps *p, const char *what, int rc)
{
	pr_warn("erhai_pps: %s failed rc=%d (state %s); safe exit to 5 V\n",
		what, rc, pps_state_names[p->state]);
}

/* ---- pack reads: prefer the real pack gauge, fall back to the ADSP battery ---- */
static struct power_supply *pps_bat_psy(void)
{
	struct power_supply *psy = power_supply_get_by_name("bq27z561-0");

	if (!psy)
		psy = power_supply_get_by_name("erhai-adsp-bat");
	return psy;
}

/* the value goes through *out: a discharging pack reads a negative
 * current_now, which is a reading, not an errno (lab c3 run 1) */
static int pps_psy_int(struct power_supply *psy, enum power_supply_property prop,
		       int *out)
{
	union power_supply_propval val = { };
	int rc;

	rc = power_supply_get_property(psy, prop, &val);
	if (!rc)
		*out = val.intval;
	return rc;
}

/* fills p->vbat_mv / p->ibat_ma / p->soc / p->temp_c; returns 0 on success */
static int pps_read_battery(struct erhai_pps *p)
{
	struct power_supply *psy = pps_bat_psy();
	int v, i, s, t;

	if (!psy)
		return -ENODEV;

	if (pps_psy_int(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &v) ||
	    pps_psy_int(psy, POWER_SUPPLY_PROP_CURRENT_NOW, &i) ||
	    pps_psy_int(psy, POWER_SUPPLY_PROP_CAPACITY, &s) ||
	    pps_psy_int(psy, POWER_SUPPLY_PROP_TEMP, &t)) {
		power_supply_put(psy);
		return -EIO;
	}
	power_supply_put(psy);

	/* sysfs battery: voltage_now uV -> mV; current_now uA -> mA; temp 0.1C -> C */
	p->vbat_mv = v / 1000;
	p->ibat_ma = i / 1000;
	p->soc = s;
	p->temp_c = t / 10;
	return 0;
}

/* reads VBUS through the ADSP (USB_VOLT_NOW in uV) */
static int pps_read_vbus(struct erhai_pps *p)
{
	int v = pps_usb_get(1);			/* USB_VOLT_NOW, uV */

	if (v < 0)
		return v;
	p->vbus_mv = v / 1000;
	return 0;
}

static bool pps_deployable(struct erhai_pps *p, bool *vooc_engaged)
{
	int real, pps_type, fct;

	*vooc_engaged = false;

	real = pps_usb_get(PPS_PROP_USB_REAL_TYPE);
	pps_type = pps_usb_get(PPS_PROP_USB_GET_PPS_TYPE);
	fct = pps_usb_get(PPS_PROP_USB_VOOC_FAST_CHG_TYPE);

	if (real != PPS_USB_TYPE_PD_PPS || pps_type != 1)
		return false;
	if (fct >= (int)pps_vooc_min || pps_sc_delivering() ||
	    pps_sc_identifying()) {
		*vooc_engaged = true;
		return false;
	}
	if (pps_read_battery(p))
		return false;
	if (erhai_otg_charge_inhibited_at_soc(p->soc) ||
	    p->soc >= (int)pps_soc_stop)
		return false;
	if (p->vbat_mv < (int)pps_vbat_min_mv ||
	    p->vbat_mv > (int)pps_vbat_max_mv)
		return false;
	if (p->temp_c < pps_temp_min_c || p->temp_c > pps_temp_max_c)
		return false;
	return true;
}


/* ---- the 5 V revert ---- */
static int pps_revert(struct erhai_pps *p)
{
	int rc, online, vbus;

	/* Draft: no restore/renegotiation when firmware state is unknown. */
	online = pps_usb_get(0);
	if (online < 0)
		return online;
	if (!online) {
		vbus = pps_usb_get(1);
		if (vbus < 0)
			return vbus;
		if (vbus > 1000000)
			return -EAGAIN;
		/* Confirmed physical absence: no charging request on detach. */
		goto clear;
	}

	/* Keep the existing safe-voltage exit; never request a higher PDO here.
	 * Every step must be acknowledged before we move to the next.
	 */
#define PPS_RESTORE(call) do { rc = (call); if (rc) return rc; } while (0)
	PPS_RESTORE(pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, 2000));
	PPS_RESTORE(pps_usb_set(PPS_PROP_USB_SET_PPS_VOLT, 5000));
	if (pps_cp_init)
		PPS_RESTORE(pps_usb_set(PPS_PROP_USB_PPS_MOS_CTRL, 0));
	PPS_RESTORE(pps_batt_set(PPS_PROP_BATT_AP_FASTCHG_ALLOW, 0));
	PPS_RESTORE(pps_batt_set(PPS_PROP_BATT_CHG_CTRL_LIM, 0));
	PPS_RESTORE(pps_usb_set(PPS_PROP_USB_PPS_VOOCPHY_ENABLE, 0));
	/* As in yzddmr6: exit the APDO explicitly, not merely a lower request. */
	PPS_RESTORE(pps_batt_set(PPS_PROP_BATT_SET_PDO, PPS_PD_FIXED_5V_MV));

	/* ACK is acceptance, not a voltage verification. */
	vbus = pps_usb_get(1);
	if (vbus < 0)
		return vbus;
	if (vbus < 4500000 || vbus > 5500000)
		return -EAGAIN;
	if (pps_usb_get(0) <= 0)
		return -EAGAIN;

	/* Existing policy gate; full cross-writer serialization is still a
	 * separate prerequisite. No increase of SOC, temperature or pack limits.
	 */
	PPS_RESTORE(pps_batt_set(PPS_PROP_BATT_CHG_EN,
				erhai_otg_charge_inhibited() ? 0 : 1));
	PPS_RESTORE(pps_usb_set(PPS_PROP_USB_INPUT_CURR_LIMIT, PPS_ICL_UNSUSPEND));
#undef PPS_RESTORE

clear:
	p->set_volt_mv = 0;
	p->set_curr_ma = 0;
	p->stall_count = 0;
	p->buck_off = false;
	p->cp_lift_since = 0;
	p->slave_since = 0;
	p->plug_logged = false;
	return 0;
}

/* ---- state transitions ---- */
static void pps_enter(struct erhai_pps *p, enum pps_state st, const char *why)
{
	if (p->state != st && st != PPS_EXIT)
		pr_info("erhai_pps: %s -> %s%s%s%s\n",
			pps_state_names[p->state], pps_state_names[st],
			why ? " (" : "", why ?: "", why ? ")" : "");
	p->state = st;
	p->state_since = jiffies;
	if (st == PPS_IDLE)
		p->last_reason = NULL;
	if (st == PPS_ARMED)
		p->armed_since = jiffies;
	if (st == PPS_RAMP)
		p->ramp_since = jiffies;
}

/* A single, bounded read ONLY after v3 cleanup succeeded, nominal 5V
 * observed, both actual CHG_EN bits off, and no serial activity. Log the
 * evidence; never use this observation as authority to change VBUS/ICL.
 * Caller holds pps_lock. No other writes, retry, new timer or wakeup. */
static void pps_diag_pdo_once(struct erhai_pps *p)
{
	int (*both_off)(void);
	int ret;

	if (!READ_ONCE(pps_diag_pdo_after_stop) || p->pdo_diag_done ||
	    !p->last_reason || strcmp(p->last_reason, PPS_EXIT_REASON_SOC))
		return;
	p->pdo_diag_done = true;
	if (pps_usb_get(0) != 1 || pps_read_vbus(p) ||
	    p->vbus_mv < 4500 || p->vbus_mv > 5500 ||
	    pps_sc_delivering() || pps_sc_identifying())
		return;
	both_off = symbol_get(sc8547a_pps_both_off);
	if (!both_off)
		return;
	ret = both_off();
	symbol_put(sc8547a_pps_both_off);
	if (ret)
		return;
	ret = pps_pd9v_pdo_ma();
	pr_info("erhai_pps: post-stop PDO diagnostic (not a request): fixed9 %d mA\n", ret);
}

static int pps_verify_both_pumps_off(void)
{
	int (*both_off)(void);
	int rc;

	both_off = symbol_get(sc8547a_pps_both_off);
	if (!both_off)
		return -ENODEV;
	rc = both_off();
	symbol_put(sc8547a_pps_both_off);
	return rc;
}

static void pps_finish_exit(struct erhai_pps *p)
{
	/* Software ownership alone is not a physical CHG_EN readback.
	 * Do not drop the input voltage while either pump may be latched. */
	if (pps_cp_drop() || pps_verify_both_pumps_off()) {
		pr_warn_ratelimited("erhai_pps: CP stop unconfirmed; delaying buck handoff\n");
		return;
	}
	if (p->adc_held) {
		pps_sc_adc_hold(false);
		p->adc_held = false;
	}
	if (pps_revert(p)) {
		pr_warn_ratelimited("erhai_pps: 5 V cleanup pending; retrying\n");
		return;
	}
	p->host_charge_owned = false;
	/* pps_revert has confirmed 5V/disconnect. Only a clean SOC
	 * cutoff (not a thermal, voltage or transport fault) qualifies
	 * a previously PPS-classified source for fixed PD. */
	p->post_pps_soc_stop = p->last_reason &&
		!strcmp(p->last_reason, PPS_EXIT_REASON_SOC);
	pps_diag_pdo_once(p);
	pps_enter(p, PPS_IDLE, NULL);
}

static void pps_exit(struct erhai_pps *p, const char *reason)
{
	if (p->state == PPS_IDLE || p->state == PPS_EXIT)
		return;
	p->last_reason = reason;
	p->exits++;
	p->charg_ticks = 0;
	pr_info("erhai_pps: exit: %s\n", reason);
	trace_erhai_pps_cp_event(reason, 0, -1, -1, -1, p->set_volt_mv);
	/* drop the charge pump BEFORE the 5 V revert: at 5 V the 2:1 window is
	 * gone and a latched CHG_EN has nothing to drive but also no watchdog. */
	pps_enter(p, PPS_EXIT, reason);
	pps_finish_exit(p);
}

/* ---- pump controller (c3): the vendor recipe, docs/vendor-pps.md ---- */

/* PPS request as the vendor sends it: VOLT then CURR, always both
 * (oplus_chg_set_pps_config, adsp.c:10302-10303) */
static int pps_pdo_set(struct erhai_pps *p, unsigned int mv, unsigned int ma)
{
	int rc = pps_usb_set(PPS_PROP_USB_SET_PPS_VOLT, mv);

	if (rc)
		return rc;
	p->set_volt_mv = mv;
	rc = pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, ma);
	if (!rc)
		p->set_curr_ma = ma;
	return rc;
}

/* buck input suspend for the pump (vendor WIRED_CHARGE_SUSPEND -> ICL 0,
 * adsp.c:6294); resume writes the vendor's unsuspend value, 0xFFFFFFFF:
 * after a 0 the ADSP ignores an ordinary limit (lab, c4 build 7: input stuck
 * at 0.1 W after "ICL 3000000"; 0xFFFFFFFF released it at once) */
static int pps_buck_set(struct erhai_pps *p, bool off)
{
	int rc;

	if (p->buck_off == off)
		return 0;
	rc = pps_usb_set(PPS_PROP_USB_INPUT_CURR_LIMIT,
			 off ? 0 : PPS_ICL_UNSUSPEND);
	if (rc) {
		pr_warn("erhai_pps: buck %s failed rc=%d\n",
			off ? "suspend" : "resume", rc);
		return rc;
	}
	p->buck_off = off;
	trace_erhai_pps_cp_event(off ? "buck-off" : "buck-on", 0, -1, -1, -1,
				 p->set_volt_mv);
	return 0;
}

/*
 * The guard: a pump that stops (drop, failed entry, taper, disabled) hands
 * the plug straight back to the buck in the same poll.  Counted stops start
 * the re-arm hold-off.  Non-zero only when the buck could not be resumed;
 * the caller then exits, and the revert writes the ICL again.
 */
static int pps_cp_release(struct erhai_pps *p, const char *why, bool count)
{
	if (pps_cp_drop())
		return -EIO; /* do not resume buck until both pumps stopped */
	p->cp_lift_since = 0;
	p->slave_since = 0;
	if (count) {
		p->cp_rearms++;
		p->cp_holdoff_until = jiffies + msecs_to_jiffies(pps_cp_rearm_ms);
		pr_info("erhai_pps: CP %s - buck path (attempt %u/%u, next in %u ms)\n",
			why, p->cp_rearms, pps_cp_rearm_max, pps_cp_rearm_ms);
	}
	return pps_buck_set(p, false);
}

/*
 * One pump step per poll while CHARGING.  Not engaged: once the PPS current
 * is at its target (engaging during the ramp starves the pump, lab
 * Experiment 4), suspend the buck so the bus is unloaded, request
 * 2*vbat + pps_cp_entry_margin_mv, and engage when the chip window opens
 * (vendor pps.c:1881-2014).  Engaged: feed the watchdog and servo the PPS
 * voltage on the pump's own ibus, 40 mV at a time (vendor pps.c:3242-3361).
 * Returns non-zero when the engine must exit.
 */
/*
 * Second pump, run like the VOOC path's dual-CP engage (sc8547a.c): close it
 * once the first pump carries pps_cp_slave_engage_ma with at least
 * pps_cp_slave_min_diff_mv of headroom, keep retrying the latch
 * inside pps_cp_slave_settle_ms, then drop it after pps_cp_slave_drop_ticks
 * polls with it unlatched or both pumps under pps_cp_slave_drop_ma.  Returns
 * the second pump's bus current, so the caller servos on the total.
 */
static int pps_cp_slave_step(struct erhai_pps *p, int cibus, int diff)
{
	const struct erhai_pps_slave_api *sl = pps_slave_get();
	int sibus = 0;
	bool latched;

	if (!sl)
		return 0;
	if (!pps_cp_slave_enable) {
		if (p->slave_since) {
			if (sl->disengage())
				return -EIO;
			p->slave_since = 0;
		}
		return 0;
	}
	latched = sl->state(&sibus);
	if (!p->slave_since) {
		if (cibus >= (int)pps_cp_slave_engage_ma &&
		    diff >= (int)pps_cp_slave_min_diff_mv &&
		    time_after_eq(jiffies, p->slave_retry_at) && !sl->engage()) {
			p->slave_since = jiffies | 1;
			p->slave_low_cnt = 0;
			pr_info("erhai_pps: CP slave closing (master ibus %d mA diff %d mV set %u mV)\n",
				cibus, diff, p->set_volt_mv);
			trace_erhai_pps_cp_event("slave-engage", 0, -1, -1, cibus,
						 p->set_volt_mv);
		}
		return 0;
	}
	if (time_before(jiffies, p->slave_since +
			msecs_to_jiffies(pps_cp_slave_settle_ms))) {
		if (!latched)
			sl->engage();	/* retry the latch while settling */
		return latched ? sibus : 0;
	}
	if (!latched || cibus + sibus < (int)pps_cp_slave_drop_ma) {
		if (++p->slave_low_cnt >= pps_cp_slave_drop_ticks) {
			if (sl->disengage())
				return -EIO;
			pr_info("erhai_pps: CP slave dropped (%s, master %d mA slave %d mA)\n",
				latched ? "low total" : "never latched", cibus, sibus);
			trace_erhai_pps_cp_event("slave-drop", latched, -1, -1,
						 cibus + sibus, p->set_volt_mv);
			p->slave_since = 0;
			p->slave_retry_at = jiffies +
					    msecs_to_jiffies(pps_cp_slave_settle_ms);
			return 0;
		}
	} else {
		p->slave_low_cnt = 0;
	}
	return latched ? sibus : 0;
}

static int pps_cp_step(struct erhai_pps *p, bool stall_due, bool *input_proven)
{
	const struct erhai_pps_sc_api *a = pps_sc_cp_get();
	unsigned int target = p->target_curr_ma;
	int cvbus, cvbat, cibus, diff, rc, need = 0;
	unsigned int nv;

	if (!a)
		return 0;
	if (!p->adc_held) {
		pps_sc_adc_hold(true);
		p->adc_held = true;
	}
	if (a->snapshot(&cvbus, &cvbat, &cibus)) {
		/* blind: never leave a pump unfed or the buck suspended */
		if (a->cp_engaged() || p->cp_lift_since)
			return pps_cp_release(p, "adc read failed", true);
		return 0;
	}
	diff = cvbus - cvbat * 2;

	if (stall_due && !a->cp_engaged())
		return 0;

	if (a->cp_engaged()) {
		rc = a->cp_feed(&cvbus, &cvbat);
		if (rc) {
			/* cvbus/cvbat are feed()'s own reads; ibus is from the
			 * snapshot just before it */
			pr_info("erhai_pps: CP feed drop rc=%d (diff %d mV ibus %d mA set %u mV)\n",
				rc, cvbus - cvbat * 2, cibus, p->set_volt_mv);
			trace_erhai_pps_cp_event("drop", rc, cvbus, cvbat, cibus,
						 p->set_volt_mv);
			p->cp_drops++;
			return pps_cp_release(p, "drop", true);
		}
		p->cp_fed_at = jiffies;
		/*
		 * If the existing stall budget is exhausted, require substantial
		 * current on the validated master ADC before any new servo action.
		 * This avoids deferring a genuine stall to make more PDO requests.
		 */
		if (stall_due && (!p->buck_off || cibus < 1000 ||
		    (unsigned int)cibus < target / 2 ||
		    (unsigned int)cibus < pps_cp_min_ibus_ma))
			return 0;
		/* steady pumping earns the attempts back: the budget is there to
		 * stop thrashing, not to count isolated drops over an hour (lab:
		 * 5 drops in 6 min, two bypass-off restarts and three adapter
		 * sags, each after minutes of steady 5 A, ended fast charging) */
		if (p->cp_rearms && pps_cp_rearm_refill_ms &&
		    time_after_eq(jiffies, p->cp_engaged_since +
				  msecs_to_jiffies(pps_cp_rearm_refill_ms))) {
			pr_info("erhai_pps: CP steady for %u ms - attempts refilled (%u used)\n",
				pps_cp_rearm_refill_ms, p->cp_rearms);
			p->cp_rearms = 0;
		}
		/* from here on cibus is both pumps together */
		rc = pps_cp_slave_step(p, cibus, diff);
		if (rc < 0)
			return rc;
		cibus += rc;
		/* switching but carrying nothing: with the buck suspended the
		 * pack would sit idle (vendor: 4 results under 300 mA) */
		if (cibus < (int)pps_cp_min_ibus_ma &&
		    time_after_eq(jiffies, p->cp_engaged_since +
				  msecs_to_jiffies(pps_cp_settle_ms))) {
			if (++p->cp_low_cnt >= 4)
				return pps_cp_release(p, "low ibus", true);
		} else {
			p->cp_low_cnt = 0;
		}
		nv = p->set_volt_mv;
		if (cibus > (int)(target + 500))
			nv -= pps_cp_vstep_over_mv;
		else if (cibus > (int)(target + pps_cp_ibus_band_ma) ||
			 p->ibat_ma > (int)pps_cp_ibat_max_ma)
			nv -= pps_cp_vstep_mv;
		else if (cibus < (int)target - (int)pps_cp_ibus_band_ma &&
			 diff < (int)pps_cp_diff_max_mv)
			nv += pps_cp_vstep_mv;
		nv = clamp_t(unsigned int, nv, cvbat * 2 + 100, pps_cp_max_volt_mv);
		if (nv != p->set_volt_mv && pps_pdo_set(p, nv, target))
			return -EIO;

		/*
		 * Regard only this poll's successful watchdog feed and valid,
		 * substantial converter input as evidence of power delivery.
		 * Battery current is net of the system load, unlike pump IBUS.
		 * Do not carry evidence across a drop, failed request or poll.
		 */
		*input_proven = p->buck_off && a->cp_engaged() &&
			cibus >= 1000 && (unsigned int)cibus >= target / 2 &&
			(unsigned int)cibus >= pps_cp_min_ibus_ma &&
			time_before(jiffies, p->cp_fed_at + msecs_to_jiffies(1000));
		return 0;
	}

	if (p->cp_rearms >= pps_cp_rearm_max ||
	    time_before(jiffies, p->cp_holdoff_until) ||
	    p->set_curr_ma < target)
		return 0;

	if (!p->cp_lift_since) {
		if (pps_cp_buck_suspend && pps_buck_set(p, true)) {
			p->cp_rearms++;
			p->cp_holdoff_until = jiffies +
					      msecs_to_jiffies(pps_cp_rearm_ms);
			return 0;
		}
		nv = min_t(unsigned int,
			   roundup(cvbat * 2 + pps_cp_entry_margin_mv, 20),
			   pps_cp_max_volt_mv);
		p->cp_lift_since = jiffies | 1;
		pr_info("erhai_pps: CP entry: buck %s, request %u mV at %u mA (chip vbat %d mV diff %d mV)\n",
			p->buck_off ? "suspended" : "on", nv, target, cvbat, diff);
		return pps_pdo_set(p, nv, target);
	}

	rc = a->cp_engage(&need);
	if (rc == 0) {
		p->cp_lift_since = 0;
		p->cp_engaged_since = jiffies;
		p->cp_fed_at = jiffies;
		p->cp_low_cnt = 0;
		p->cp_engages++;
		pr_info("erhai_pps: CP 2:1 ENGAGED (chip vbus %d mV vbat %d mV diff %d mV ibus %d mA set %u mV)\n",
			cvbus, cvbat, diff, cibus, p->set_volt_mv);
		trace_erhai_pps_cp_event("engage", 0, cvbus, cvbat, cibus,
					 p->set_volt_mv);
		return 0;
	}
	/*
	 * Not in the pump's window yet: walk the request toward it, as the
	 * vendor does (pps.c:2020-2035), instead of waiting on one shot.  The
	 * unloaded bus overshoots the request by up to ~250 mV (c4 build 7:
	 * diff 708-783 mV for a 2*vbat + 450 request, 5 timeouts in a row).
	 */
	if (rc == -EAGAIN) {
		nv = p->set_volt_mv;
		if (diff > (int)pps_cp_diff_max_mv)
			nv -= pps_cp_vstep_over_mv;
		else if (diff < (int)pps_cp_entry_margin_mv / 2)
			nv += pps_cp_vstep_over_mv;
		nv = clamp_t(unsigned int, nv, cvbat * 2 + 100, pps_cp_max_volt_mv);
		if (nv != p->set_volt_mv && pps_pdo_set(p, nv, target))
			return -EIO;
	}
	if (time_after_eq(jiffies, p->cp_lift_since +
			  msecs_to_jiffies(pps_cp_lift_ms))) {
		pr_info("erhai_pps: CP entry timed out (diff %d mV, engage rc=%d)\n",
			diff, rc);
		return pps_cp_release(p, "entry timeout", true);
	}
	return 0;
}


/* ---- fixed 9 V PD ---- */
/* the source's 9 V fixed PDO current in mA, 0 = no such PDO, <0 = unknown */
static int pps_pd9v_pdo_caps(int *five_ma, unsigned int *index)
{
	u32 pdo[PPS_PD_SRC_PDOS];
	int i, n;

	n = erhai_otg_adsp_src_pdos(pdo, ARRAY_SIZE(pdo));
	if (n <= 0)
		return n ? n : -ENODATA;
	/* The transport requires the mandatory first vSafe5V PDO. */
	if (five_ma)
		*five_ma = (pdo[0] & 0x3ff) * 10;
	for (i = 0; i < n; i++) {
		if ((pdo[i] >> 30) == 3 && ((pdo[i] >> 28) & 3) == 0)
			/* PPS APDO: 100 mV units in 24:17 / 15:8, 50 mA in 6:0 */
			pr_info("erhai_pps: source PDO %d: PPS %u-%u mV %u mA (%08x)\n",
				i, ((pdo[i] >> 8) & 0xff) * 100,
				((pdo[i] >> 17) & 0xff) * 100,
				(pdo[i] & 0x7f) * 50, pdo[i]);
		else if ((pdo[i] >> 30) == 0)
			pr_info("erhai_pps: source PDO %d: fixed %u mV %u mA (%08x)\n",
				i, ((pdo[i] >> 10) & 0x3ff) * 50,
				(pdo[i] & 0x3ff) * 10, pdo[i]);
		else
			pr_info("erhai_pps: source PDO %d: type %u (%08x)\n",
				i, pdo[i] >> 30, pdo[i]);
	}
	for (i = 0; i < n; i++) {
		/* fixed supply: type 31:30 = 0, 50 mV units in 19:10, 10 mA in 9:0 */
		if ((pdo[i] >> 30) == 0 &&
		    ((pdo[i] >> 10) & 0x3ff) * 50 == PPS_PD_FIXED_9V_MV) {
			if (index)
				*index = i + 1; /* RDO object position is one based */
			return (pdo[i] & 0x3ff) * 10;
		}
	}
	return 0;
}

static int pps_pd9v_pdo_ma(void)
{
	return pps_pd9v_pdo_caps(NULL, NULL);
}

/* Fixed PD state is distinct from APDO/CP state. No GLINK wait while a
 * physical pump is enabled. A timeout is not proof of a failed write. */
#define PD9_WAIT_CONTRACT 1
#define PD9_ACTIVE 2
#define PD9_RESTORE 3
#define PD9_LOCKED 4
#define PD9_VERIFY_MS 15000
#define PD9_RESTORE_VERIFY_MS 6000
#define PD9_RESTORE_ATTEMPTS 3
#define PD9_ROLE_STABLE_MS 5000
struct pps_fixed_pd_owner {
	int (*acquire)(u64);
	int (*check)(u64);
	void (*release)(u64);
};

/* Reuse existing USB/UCSI session generation; no mux, host or DP write.
 * A role change invalidates negotiation evidence. Require a stable
 * generation before requesting OR restoring voltage. */
extern unsigned int erhai_usb_session_generation(void);
static bool pps_pd_role_stable(struct erhai_pps *p)
{
	static unsigned int (*generation)(void);
	unsigned int gen;

	if (!generation)
		generation = (void *)symbol_get(erhai_usb_session_generation);
	if (!generation)
		return false;
	gen = generation();
	if (!p->pd_role_gen_valid || p->pd_role_gen != gen) {
		p->pd_role_gen_valid = true;
		p->pd_role_gen = gen;
		p->pd_role_since = jiffies;
		return false;
	}
	return time_after_eq(jiffies, p->pd_role_since +
			     msecs_to_jiffies(PD9_ROLE_STABLE_MS));
}

static const struct pps_fixed_pd_owner *pps_fixed_pd_owner_get(void)
{
	static struct pps_fixed_pd_owner api;

	if (!api.acquire) {
		api.acquire = (void *)symbol_get(sc8547a_fixed_pd_acquire);
		api.check = (void *)symbol_get(sc8547a_fixed_pd_check);
		api.release = (void *)symbol_get(sc8547a_fixed_pd_release);
		if (!api.acquire || !api.check || !api.release) {
			if (api.acquire)
				symbol_put(sc8547a_fixed_pd_acquire);
			if (api.check)
				symbol_put(sc8547a_fixed_pd_check);
			if (api.release)
				symbol_put(sc8547a_fixed_pd_release);
			memset(&api, 0, sizeof(api));
			return NULL;
		}
	}
	return &api;
}

static void pps_pd9v_release(struct erhai_pps *p)
{
	const struct pps_fixed_pd_owner *a = pps_fixed_pd_owner_get();

	if (a && p->pd9v_reserved)
		a->release(p->pd9v_epoch);
	p->pd9v_reserved = false;
}

static bool pps_pd9v_same_source(struct erhai_pps *p)
{
	u64 epoch;

	return !pps_charge_epoch(&epoch) && epoch == p->pd9v_epoch;
}

/* Failure to read the epoch is not a physical disconnect. */
static bool pps_pd9v_new_source(struct erhai_pps *p)
{
	u64 epoch;

	return !pps_charge_epoch(&epoch) && epoch != p->pd9v_epoch;
}

static bool pps_pd9v_owner_ok(struct erhai_pps *p)
{
	const struct pps_fixed_pd_owner *a = pps_fixed_pd_owner_get();

	return a && p->pd9v_reserved && pps_pd9v_same_source(p) &&
	       !a->check(p->pd9v_epoch);
}

/* Fixed-PD system input and direct battery charging are distinct.
 * Only the explicit manual vote qualifies; physical CP-off reservation,
 * fresh hardware BATT_CHG_EN=0, SOC/temperature/voltage and a noncharging
 * pack must all agree. Thermal or cap holds never authorize this path.
 */
static bool pps_pd9v_policy_ok(struct erhai_pps *p)
{
	int real = pps_usb_get(PPS_PROP_USB_REAL_TYPE);
	int fct = pps_usb_get(PPS_PROP_USB_VOOC_FAST_CHG_TYPE);
	bool manual = p->pd9v_system_only;

	if (!READ_ONCE(pps_pd9v_enable) || !READ_ONCE(pps_enable) ||
	    pps_usb_get(0) != 1 || fct < 0 || fct >= (int)pps_vooc_min ||
	    (real != PPS_USB_TYPE_PD &&
	     !(real == PPS_USB_TYPE_PD_PPS &&
	       (p->post_pps_soc_stop || manual))) ||
	    pps_sc_delivering() || pps_sc_identifying() ||
	    pps_read_battery(p) ||
	    p->temp_c < pps_temp_min_c || p->temp_c > pps_temp_max_c ||
	    p->vbat_mv < (int)pps_vbat_min_mv || p->vbat_mv >= (int)pps_vbat_max_mv)
		return false;
	if (!manual)
		return !erhai_otg_charge_inhibited_at_soc(p->soc);

	/* Require fresh pack observations: conservative margin against
	 * unknown/noisy samples; never continue a positive net charge.
	 * The existing independent pump ownership/readbacks still apply.
	 */
	return p->temp_c >= 5 && p->temp_c < 42 && p->soc >= 15 &&
	       p->ibat_ma <= 200 && erhai_otg_manual_hold_requested() &&
	       !pps_verify_both_pumps_off() && !erhai_otg_system_hold_check();
}

static int pps_pd9v_input_set(struct erhai_pps *p, u32 opcode, u32 property,
			      u32 value)
{
	if (p->pd9v_user_ma != READ_ONCE(pps_pd9v_icl_ma) ||
	    (opcode == PPS_USB_OP_SET && property == PPS_PROP_USB_INPUT_CURR_LIMIT &&
	     value > p->pd9v_user_ma * 1000))
		return -EPERM;
	if (p->pd9v_system_only)
		return erhai_otg_fixed_pd_system_set(opcode, property, value);
	return erhai_otg_fixed_pd_set(opcode, property, value, false);
}

static void pps_pd9v_restore(struct erhai_pps *p, const char *why)
{
	pr_info("erhai_pps: fixed PD returning to 5 V (%s)\n", why);
	p->pd9v = PD9_RESTORE;
	p->pd9v_restore_attempts = 0;
	p->pd9v_safe_samples = 0;
	p->pd9v_restore_ack = false;
	p->pd9v_deadline = 0;
}

static int pps_pd_sink_snapshot(u32 *rdo, unsigned long *stamp);

/* On confirmed rollback, restore only our own 500 mA transition vote.
 * Never override a different owner or a lower thermal/firmware limit. */
static void pps_pd9v_restore_input(struct erhai_pps *p)
{
	unsigned long stamp;
	u32 rdo;
	unsigned int limit;
	int rc, live;

	if (p->pd9v_saved_icl <= 0 ||
	    pps_pd_sink_snapshot(&rdo, &stamp) ||
	    !time_after(stamp, p->pd9v_restore_stamp) ||
	    ((rdo >> 28) & 0xf) != 1 ||
	    !pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen ||
	    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p) ||
	    p->pd9v_user_ma != READ_ONCE(pps_pd9v_icl_ma) ||
	    pps_read_vbus(p) || p->vbus_mv < 4500 || p->vbus_mv > 5500)
		return;

	limit = min3((unsigned int)p->pd9v_saved_icl,
		     p->pd9v_five_ma * 1000, p->pd9v_user_ma * 1000);
	limit = min(limit, 3000000U);
	live = pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
	if (live != p->pd9v_transition_ma * 1000 || limit <= live ||
	    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p) ||
	    !pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen)
		return;

	rc = pps_pd9v_input_set(p, PPS_USB_OP_SET,
				 PPS_PROP_USB_INPUT_CURR_LIMIT, limit);
	live = rc ? rc : pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
	if (!rc && live > 0 && live <= limit) {
		pr_info("erhai_pps: nominal 5 V restored prior input limit %d mA\n",
			live / 1000);
		return;
	}
	/* Uncertain upward ACK/readback: lower conservatively while we
	 * still own this exact source; never retry the increase. */
	if (pps_pd9v_owner_ok(p) && pps_pd_role_stable(p) &&
	    p->pd_role_gen == p->pd_attempt_gen)
		erhai_otg_fixed_pd_set(PPS_USB_OP_SET,
				       PPS_PROP_USB_INPUT_CURR_LIMIT,
				       p->pd9v_transition_ma * 1000, true);
	pr_warn("erhai_pps: fixed PD 5 V input restore unconfirmed rc=%d live=%d\n",
		rc, live);
}

static void pps_pd9v_restore_poll(struct erhai_pps *p)
{
	int rc, current_icl;

	/* Physical absence or a new epoch retires the prior owner's
	 * software state without sending commands to a different source. */
	if (pps_pd9v_new_source(p)) {
		pps_pd9v_release(p);
		p->pd9v = 0;
		p->post_pps_soc_stop = false;
		p->pd9v_system_only = false;
		p->pd9v_attempted_modes = 0;
		return;
	}
	if (!pps_pd_role_stable(p) || !pps_pd9v_owner_ok(p) ||
	    pps_usb_get(0) != 1 || pps_read_vbus(p))
		return;
	/* Even when the first sample is 5V, a timed-out 9V command may
	 * arrive late. Send an explicit 5V restore first, then require
	 * two consecutive nominal samples after an acknowledged restore. */
	if (p->pd9v_restore_ack && p->pd9v_restore_attempts && p->pd9v_deadline &&
	    time_after_eq(jiffies, p->pd9v_deadline) &&
	    p->vbus_mv >= 4500 && p->vbus_mv <= 5500) {
		if (++p->pd9v_safe_samples < 2)
			return;
		/* Only restore a prior safe vote when every policy agrees. */
		pps_pd9v_restore_input(p);
		pps_pd9v_release(p);
		p->pd9v = -1;
		pr_info("erhai_pps: fixed PD verified nominal 5 V\n");
		return;
	}
	p->pd9v_safe_samples = 0;
	if (p->pd9v_deadline && time_before(jiffies, p->pd9v_deadline))
		return;
	if (p->pd9v_restore_attempts >= PD9_RESTORE_ATTEMPTS) {
		p->pd9v = PD9_LOCKED;
		pr_warn("erhai_pps: fixed PD restore unverified, pump reservation retained until detach\n");
		return;
	}
	p->pd9v_restore_attempts++;
	current_icl = pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
	rc = 0;
	if (current_icl > p->pd9v_transition_ma * 1000)
		rc = erhai_otg_fixed_pd_set(PPS_USB_OP_SET, PPS_PROP_USB_INPUT_CURR_LIMIT,
					 p->pd9v_transition_ma * 1000, true);
	if (!rc) {
		if (!pps_pd9v_owner_ok(p))
			rc = -ESTALE;
		else {
			p->pd9v_restore_stamp = jiffies;
			rc = erhai_otg_fixed_pd_set(PPS_BATT_OP_SET, PPS_PROP_BATT_SET_PDO,
						PPS_PD_FIXED_5V_MV, true);
		}
	}
	p->pd9v_restore_ack = !rc;
	p->pd9v_deadline = jiffies + msecs_to_jiffies(PD9_RESTORE_VERIFY_MS);
	if (rc)
		pr_warn("erhai_pps: fixed PD restore request rc=%d\n", rc);
}

extern int erhai_ucsi_pd_sink_snapshot(u32 *rdo, unsigned long *stamp);

static int pps_pd_sink_snapshot(u32 *rdo, unsigned long *stamp)
{
	int (*read)(u32 *, unsigned long *);
	int ret;

	read = symbol_get(erhai_ucsi_pd_sink_snapshot);
	if (!read)
		return -ENODEV;
	ret = read(rdo, stamp);
	symbol_put(erhai_ucsi_pd_sink_snapshot);
	return ret;
}

/* RDO object position must identify the fixed PDO discovered in this
 * session. An APDO at a similar voltage is not proof of fixed PD. */
static bool pps_pd9v_confirm(struct erhai_pps *p, u32 rdo, unsigned long stamp)
{
	if (((rdo >> 28) & 0xf) != p->pd9v_pdo_index ||
	    !time_after(stamp, p->pd9v_request_stamp) ||
	    p->vbus_mv < 8500 || p->vbus_mv > 9500) {
		p->pd9v_confirm_samples = 0;
		p->pd9v_last_stamp = 0;
		return false;
	}
	if (stamp != p->pd9v_last_stamp) {
		p->pd9v_last_stamp = stamp;
		if (p->pd9v_confirm_samples < 2)
			p->pd9v_confirm_samples++;
	}
	return p->pd9v_confirm_samples >= 2;
}

static void pps_pd9v_poll(struct erhai_pps *p)
{
	const struct pps_fixed_pd_owner *a;
	int five_ma = 0, ma, rc, icl, contract_rc;
	u64 epoch;
	u32 rdo = 0;
	unsigned long stamp = 0;

	/* Always service an in-progress transition even if module parameters
	 * changed or PPS would now be deployable. Never overlap contracts. */
	if (p->pd9v == PD9_RESTORE) {
		pps_pd9v_restore_poll(p);
		return;
	}
	if (p->pd9v == PD9_LOCKED)
		return;
	if (p->pd9v == PD9_WAIT_CONTRACT || p->pd9v == PD9_ACTIVE) {
		if (!pps_pd_role_stable(p) ||
		    p->pd_role_gen != p->pd_attempt_gen ||
		    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p) ||
		    p->pd9v_user_ma != READ_ONCE(pps_pd9v_icl_ma) ||
		    pps_read_vbus(p)) {
			pps_pd9v_restore(p, "policy/owner/readback changed");
			return;
		}
		contract_rc = pps_pd_sink_snapshot(&rdo, &stamp);
		/* The ADSP source class can remain PD_PPS after a fixed PDO
		 * request. Validate actual RDO plus measured VBUS instead. */
		if (contract_rc || !pps_pd9v_confirm(p, rdo, stamp)) {
			if (contract_rc) {
				p->pd9v_confirm_samples = 0;
				p->pd9v_last_stamp = 0;
			}
			if (p->pd9v == PD9_WAIT_CONTRACT && p->vbus_mv <= 9500 &&
			    time_before(jiffies, p->pd9v_deadline))
				return;
			pr_warn("erhai_pps: fixed PD unconfirmed: VBUS=%d mV real_type=%d UCSI=%d rdo=%08x expected_pos=%u samples=%u\n",
				p->vbus_mv, pps_usb_get(PPS_PROP_USB_REAL_TYPE),
				contract_rc, rdo, p->pd9v_pdo_index,
				p->pd9v_confirm_samples);
			pps_pd9v_restore(p, "fixed 9 V unconfirmed");
			return;
		}
		if (p->pd9v == PD9_WAIT_CONTRACT) {
			if (!pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen ||
			    !pps_pd9v_owner_ok(p)) {
				pps_pd9v_restore(p, "role changed before final ICL");
				return;
			}
			/* Apply final ICL only AFTER voltage and protocol readback. */
			rc = pps_pd9v_input_set(p, PPS_USB_OP_SET, PPS_PROP_USB_INPUT_CURR_LIMIT,
						 p->pd9v_icl_ma * 1000);
			icl = rc ? rc : pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
			if (icl <= 0 || icl > p->pd9v_icl_ma * 1000 ||
			    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p) ||
			    !pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen ||
			    pps_pd_sink_snapshot(&rdo, &stamp) || pps_read_vbus(p) ||
			    !pps_pd9v_confirm(p, rdo, stamp)) {
				pps_pd9v_restore(p, "final input limit unconfirmed");
				return;
			}
			p->pd9v = PD9_ACTIVE;
			pr_info("erhai_pps: fixed PD verified %d mV, ICL %d mA\n",
				p->vbus_mv, icl / 1000);
		}
		return;
	}

	/* Pick the mode once before reserving. A hold transition while
	 * a contract is active is handled by policy failure and rollback.
	 * A newly attached PPS-classified source can already be at 5 V
	 * with manual hold set. Actual 5 V and fresh sink snapshot,
	 * not the previous PDO index, gate the request; the final
	 * fixed PDO still needs distinct RDO + measured VBUS readback.
	 */
	p->pd9v_system_only = erhai_otg_manual_hold_requested();
	if (p->pd9v < 0 &&
	    !(p->pd9v_attempted_modes & BIT(p->pd9v_system_only)))
		p->pd9v = 0;
	if (p->pd9v < 0 || !pps_pd_role_stable(p) ||
	    pps_pd_sink_snapshot(&rdo, &stamp) ||
	    time_before(jiffies, p->plug_since + msecs_to_jiffies(pps_identify_ms)) ||
	    pps_read_vbus(p) || p->vbus_mv < 4500 || p->vbus_mv > 5500 ||
	    pps_charge_epoch(&epoch) || !pps_pd9v_policy_ok(p))
		return;
	a = pps_fixed_pd_owner_get();
	if (!a || a->acquire(epoch))
		return;
	p->pd9v_epoch = epoch;
	p->pd_attempt_gen = p->pd_role_gen;
	p->pd9v_reserved = true;
	p->pd9v_attempted_modes |= BIT(p->pd9v_system_only);
	p->pd9v_pdo_index = 0;
	ma = pps_pd9v_pdo_caps(&five_ma, &p->pd9v_pdo_index);
	p->pd9v_user_ma = READ_ONCE(pps_pd9v_icl_ma);
	if (ma <= 0 || five_ma <= 0 || !p->pd9v_user_ma || !p->pd9v_pdo_index ||
	    pps_pd_sink_snapshot(&rdo, &stamp) ||
	    !pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen ||
	    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p) ||
	    pps_read_vbus(p) || p->vbus_mv < 4500 || p->vbus_mv > 5500) {
		pps_pd9v_release(p);
		p->pd9v = -1;
		pr_info("erhai_pps: fixed PD no verified usable 9 V PDO (%d)\n", ma);
		return;
	}
	/* Never request above standard 3A fixed-PD, source PDO, or user cap. */
	p->pd9v_icl_ma = min3((unsigned int)ma, p->pd9v_user_ma, 3000U);
	p->pd9v_five_ma = min((unsigned int)five_ma, 3000U);
	p->pd9v_saved_icl = pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
	p->pd9v_transition_ma = min3((unsigned int)five_ma,
					p->pd9v_icl_ma, 500U);
	rc = pps_pd9v_input_set(p, PPS_USB_OP_SET, PPS_PROP_USB_INPUT_CURR_LIMIT,
				 p->pd9v_transition_ma * 1000);
	icl = rc ? rc : pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);
	if (icl <= 0 || icl > p->pd9v_transition_ma * 1000 ||
	    !pps_pd_role_stable(p) || p->pd_role_gen != p->pd_attempt_gen ||
	    !pps_pd9v_owner_ok(p) || !pps_pd9v_policy_ok(p)) {
		pps_pd9v_restore(p, "transition ICL unconfirmed");
		return;
	}
	if (pps_pd_sink_snapshot(&rdo, &stamp)) {
		pps_pd9v_restore(p, "sink role no longer confirmed");
		return;
	}
	p->pd9v_request_stamp = jiffies;
	p->pd9v_confirm_samples = 0;
	p->pd9v_last_stamp = 0;
	/* On timeout, the voltage request may have reached firmware:
	 * reserve first and take the verified rollback path. */
	rc = pps_pd9v_input_set(p, PPS_BATT_OP_SET, PPS_PROP_BATT_SET_PDO,
				 PPS_PD_FIXED_9V_MV);
	if (rc) {
		pps_pd9v_restore(p, "9 V request failed");
		return;
	}
	p->pd9v = PD9_WAIT_CONTRACT;
	p->pd9v_deadline = jiffies + msecs_to_jiffies(PD9_VERIFY_MS);
	pr_info("erhai_pps: fixed PD 9 V requested (PDO %d mA, user %u mA, selected %u mA, system-only %d)\n",
		ma, p->pd9v_user_ma, p->pd9v_icl_ma, p->pd9v_system_only);
}

/* ---- the poll ---- */
/*
 * Keep the existing pack-stall budget unless the running CP proves
 * substantial input in this very poll. Negative net battery current under
 * system load is not evidence that the input path itself is stalled.
 */
static bool pps_pack_stalled(struct erhai_pps *p, bool lifting, bool input_proven)
{
	if (pps_stall_polls && p->vbus_mv > 7000 &&
	    p->ibat_ma < 100 && !lifting && !input_proven)
		return ++p->stall_count >= pps_stall_polls;

	p->stall_count = 0;
	return false;
}

static int pps_charge_epoch(u64 *epoch)
{
	static int (*fn)(u64 *);

	if (!fn)
		fn = (void *)symbol_get(sc8547a_get_charge_epoch);
	return fn ? fn(epoch) : -ENODEV;
}

/* Pure guard: recovery is only for the observed stale TAPER case, never
 * a same-attachment voltage/CV dip or an unproven CP/buck state. */
static bool pps_taper_reconnect_eligible(struct erhai_pps *p, int online,
					 u64 epoch)
{
	return p->state == PPS_TAPER && p->session_epoch_valid &&
	       epoch != p->session_epoch && online == 1 &&
	       p->vbus_mv >= 4500 && p->vbus_mv <= 5500 &&
	       !p->buck_off && !p->cp_lift_since &&
	       !p->slave_since;
}

static bool pps_taper_reconnect(struct erhai_pps *p, int online)
{
	int (*both_off)(void);
	u64 epoch, after;
	int ret;

	if (pps_charge_epoch(&epoch))
		return false;
	if (p->state == PPS_IDLE) {
		p->session_epoch = epoch;
		p->session_epoch_valid = true;
		return false;
	}
	if (!pps_taper_reconnect_eligible(p, online, epoch) ||
	    pps_cp_is_engaged() || pps_sc_delivering() || pps_sc_identifying())
		return false;
	both_off = symbol_get(sc8547a_pps_both_off);
	if (!both_off)
		return false;
	ret = both_off();
	symbol_put(sc8547a_pps_both_off);
	if (ret || pps_charge_epoch(&after) || after != epoch)
		return false;

	/* Do not replay the old session's charging commands onto the new
	 * adapter. Both CPs are observed off, buck wasn't suspended and VBUS
	 * is nominal 5 V. Retire only stale PPS bookkeeping; the next IDLE
	 * tick runs ordinary adapter detection, debounce and every guard. */
	if (p->adc_held) {
		pps_sc_adc_hold(false);
		p->adc_held = false;
	}
	p->host_charge_owned = false;
	p->session_epoch = epoch;
	p->plug_logged = false;
	p->pd9v = 0;
	p->pd9v_attempted_modes = 0;
	p->pd9v_system_only = false;
	p->pdo_diag_done = false;
	p->set_volt_mv = 0;
	p->set_curr_ma = 0;
	p->target_curr_ma = 0;
	p->stall_count = 0;
	p->charg_ticks = 0;
	p->cp_lift_since = 0;
	p->slave_since = 0;
	p->exits++;
	pps_enter(p, PPS_IDLE, "confirmed charger reconnect");
	return true;
}

static void pps_poll(struct erhai_pps *p)
{
	int online, rc;

	if (p->state == PPS_EXIT) {
		pps_finish_exit(p);
		return;
	}
	if (!pps_enable && !p->pd9v_reserved)
		return;

	online = pps_usb_get(0);	/* USB_ONLINE */
	if (pps_read_vbus(p) < 0)
		online = -EINVAL;	/* ADSP not up yet -> treat as offline */
	/* A known detach releases the reservation; unknown online never
	 * authorizes a new PD/PPS transaction. */
	if (p->pd9v_reserved) {
		if ((online == 0 && p->vbus_mv < 1000) ||
		    pps_pd9v_new_source(p)) {
			pps_pd9v_release(p);
			p->pd9v = 0;
			p->post_pps_soc_stop = false;
			p->pd9v_system_only = false;
			p->pd9v_attempted_modes = 0;
			p->pd_role_gen_valid = false;
			p->plug_logged = false;
		} else {
			pps_pd9v_poll(p);
			return;
		}
	}
	if (pps_taper_reconnect(p, online))
		return;

	switch (p->state) {
	case PPS_IDLE: {
		bool vooc;

		if (online <= 0) {
			/* A transport failure is not a fresh charger session. */
			if (!online && p->vbus_mv < 1000) {
				p->plug_logged = false;
				p->pd9v = 0;
				p->post_pps_soc_stop = false;
				p->pd9v_system_only = false;
				p->pd9v_attempted_modes = 0;
				p->pdo_diag_done = false;
			}
			return;
		}
		if (!p->plug_logged) {
			int icl = pps_usb_get(PPS_PROP_USB_INPUT_CURR_LIMIT);

			p->plug_logged = true;
			p->plug_since = jiffies;
			/*
			 * Every plug-in starts unsuspended: the revert at a
			 * detach runs after the cable is gone, and the ADSP appears
			 * to keep the last input limit it took while attached (0
			 * when a session ends with the pump running; "icl was" below
			 * shows what it held).  Left alone, the
			 * next fixed-PD/5 V charger never charges (lab c4 dock
			 * check: pack at -0.7..-1.1 A on the dock).
			 */
			rc = pps_usb_set(PPS_PROP_USB_INPUT_CURR_LIMIT,
					 PPS_ICL_UNSUSPEND);
			pr_info("erhai_pps: adapter online: real_type %d pps_type %d pps_max_curr %d vbus %d mV (icl was %d, unsuspend rc=%d)\n",
				pps_usb_get(PPS_PROP_USB_REAL_TYPE),
				pps_usb_get(PPS_PROP_USB_GET_PPS_TYPE),
				pps_usb_get(PPS_PROP_USB_GET_PPS_MAX_CURR),
				p->vbus_mv, icl, rc);
		}
		if (!pps_deployable(p, &vooc)) {
			pps_pd9v_poll(p);
			return;
		}
		pps_enter(p, PPS_ARMED, "PD_PPS adapter");
		return;
	}
	case PPS_ARMED: {
		bool vooc;

		if (online <= 0) {
			pps_exit(p, PPS_EXIT_REASON_DETACH);
			return;
		}
		if (pps_deployable(p, &vooc) && !vooc) {
			if (time_after_eq(jiffies, p->armed_since +
					  msecs_to_jiffies(pps_identify_ms)))
				pps_enter(p, PPS_NEGOTIATE, NULL);
			return;
		}
		if (vooc) {
			/* serial VOOC won: stand down for this plug */
			pps_exit(p, PPS_EXIT_REASON_VOOC_ENGAGED);
			return;
		}
		/* adapter vanished or no longer deployable -> back to idle */
		p->state = PPS_IDLE;
		return;
	}
	case PPS_NEGOTIATE: {
		int adapter_ma;
		bool vooc;

		/* Revalidate at the write boundary, not only in the prior ARMED poll. */
		if (online != 1 || !pps_deployable(p, &vooc) || vooc) {
			p->state = PPS_IDLE;
			return;
		}

		/*
		 * Entry sequence — ORDER IS LOAD-BEARING (live-validated 2026-09-24,
		 * 100 W Anker, b3 kernel): the ADSP charger_pd latches its PPS APDO
		 * from the first writes and grants the pack demand only after the
		 * battery profile gate is set.  The working order is:
		 *
		 *   49 PPS_EN -> 34 VOLT at TARGET (first!) -> 35 CURR -> 5 ICL,
		 * then the battery profile gate (46/24/10) and the CP PHY init
		 * (40/39) AFTER the PDO is established.
		 *
		 * Measured with the reverse/enhanced variants: CURR-before-VOLT plus
		 * either a 5.5 V seed+step-ramp (VBUS caps at ~6.64 V = ~9 W pack)
		 * or a one-shot 8.4 V request (VBUS 4.6 V); granting the gate before
		 * the PDO caps input at ~1.3 A.  The sequence below delivers
		 * 8.2-8.6 V x 3 A in ~= 24 W, pack 3.6-4 A and climbing.
		 */
		p->host_charge_owned = true;
		rc = pps_usb_set(PPS_PROP_USB_PPS_VOOCPHY_ENABLE,
				 pps_voocphy_enable ? 1 : 0);
		if (rc)
			goto fail;
		rc = pps_usb_set(PPS_PROP_USB_SET_PPS_VOLT, pps_target_volt_mv);
		if (rc)
			goto fail;
		rc = pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, pps_start_curr_ma);
		if (rc)
			goto fail;
		rc = pps_usb_set(PPS_PROP_USB_INPUT_CURR_LIMIT,
				 pps_iclim_ma * 1000);
		if (rc)
			goto fail;

		/* profile gate + CP PHY init AFTER the PDO (validated order) */
		rc = pps_batt_set(PPS_PROP_BATT_AP_FASTCHG_ALLOW, 1);
		if (rc)
			goto fail;
		rc = pps_batt_set(PPS_PROP_BATT_CHG_EN,
				  erhai_otg_charge_inhibited() ? 0 : 1);
		if (rc)
			goto fail;
		rc = pps_batt_set(PPS_PROP_BATT_CHG_CTRL_LIM, pps_fcc_ma * 1000);
		if (rc)
			goto fail;
		if (pps_cp_init) {
			rc = pps_usb_set(PPS_PROP_USB_PPS_CP_MODE_INIT, 1);
			if (rc)
				goto fail;
			rc = pps_usb_set(PPS_PROP_USB_PPS_MOS_CTRL, 1);
			if (rc)
				goto fail;
		}

		p->set_volt_mv = pps_target_volt_mv;
		p->set_curr_ma = pps_start_curr_ma;
		/* never ask for more than the adapter offers on this cable
		 * (vendor pps.c:1735-1774 caps by the adapter's max too) */
		adapter_ma = pps_usb_get(PPS_PROP_USB_GET_PPS_MAX_CURR);
		if (adapter_ma <= 0)
			adapter_ma = pps_cable_safe_ma;
		p->target_curr_ma = min3(pps_target_curr_ma, pps_max_curr_ma,
					 (unsigned int)adapter_ma);
		pr_info("erhai_pps: PPS current target %u mA (adapter offers %d mA)\n",
			p->target_curr_ma, adapter_ma);
		p->buck_off = false;
		p->cp_lift_since = 0;
		p->cp_holdoff_until = jiffies;
		p->cp_rearms = 0;
		p->sessions++;
		p->entries++;
		pps_enter(p, PPS_RAMP, NULL);
		return;

fail:
		pps_prop_err(p, "PPS ENTER", rc);
		pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
		return;
	}
	case PPS_RAMP: {
		unsigned int next, ci;

		if (online <= 0) {
			pps_exit(p, PPS_EXIT_REASON_DETACH);
			return;
		}
		/* did we actually leave 5 V in time? */
		if (time_after_eq(jiffies, p->ramp_since +
				  msecs_to_jiffies(pps_poll_ms * 6)) &&
		    p->vbus_mv < (int)pps_start_volt_mv) {
			pps_exit(p, PPS_EXIT_REASON_RAMP_TIMEOUT);
			return;
		}
		if (p->vbus_mv < (int)pps_vbus_collapse_mv) {
			pps_exit(p, PPS_EXIT_REASON_COLLAPSE);
			return;
		}
		if (p->set_volt_mv >= pps_target_volt_mv) {
			pps_enter(p, PPS_CHARGING, "VBUS at target");
			return;
		}
		next = min(p->set_volt_mv + pps_volt_step_mv, pps_target_volt_mv);
		next = min(next, pps_max_volt_mv);
		if (pps_usb_set(PPS_PROP_USB_SET_PPS_VOLT, next)) {
			pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
			return;
		}
		/* keep the input current moving toward the target */
		if (p->set_curr_ma < p->target_curr_ma) {
			ci = min(p->set_curr_ma + 250U, p->target_curr_ma);
			if (!pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, ci))
				p->set_curr_ma = ci;
		}
		p->set_volt_mv = next;
		pr_info("erhai_pps: ramp VBUS %u mV curr %u mA (read %d mV)\n",
			p->set_volt_mv, p->set_curr_ma, p->vbus_mv);
		return;
	}
	case PPS_CHARGING:
	case PPS_TAPER: {
		bool charging = (p->state == PPS_CHARGING);
		bool lifting = !!p->cp_lift_since;
		bool input_proven = false;
		bool stall_due;

		if (online <= 0) {
			pps_exit(p, PPS_EXIT_REASON_DETACH);
			return;
		}
		rc = pps_read_battery(p);
		if (rc) {
			/* blind: never sit with the buck suspended */
			if ((p->buck_off || pps_cp_is_engaged()) &&
			    pps_cp_release(p, "pack read failed", true))
				pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
			return;
		}

		/* The per-poll live user cap may be stricter than the cached vote. */
		if (erhai_otg_charge_inhibited_at_soc(p->soc)) {
			pps_exit(p, "user-policy-inhibit");
			return;
		}
		/* safety exits first */
		if (p->vbat_mv < (int)pps_vbat_min_mv) {
			pps_exit(p, PPS_EXIT_REASON_VBAT_MIN);
			return;
		}
		if (p->soc >= (int)pps_soc_stop) {
			pps_exit(p, PPS_EXIT_REASON_SOC);
			return;
		}
		if (p->temp_c < pps_temp_min_c || p->temp_c > pps_temp_max_c) {
			pps_exit(p, PPS_EXIT_REASON_TEMP);
			return;
		}
		if (p->vbus_mv < (int)pps_vbus_collapse_mv) {
			pps_exit(p, PPS_EXIT_REASON_COLLAPSE);
			return;
		}
		if (p->vbat_mv >= (int)pps_vbat_max_mv) {
			if (pps_pack_stalled(p, lifting, false)) {
				pps_exit(p, PPS_EXIT_REASON_STALL);
				return;
			}
			if (pps_cp_release(p, "taper", false)) {
				pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
				return;
			}
			if (charging)
				pps_enter(p, PPS_TAPER, "vbat at CV");
			/* taper: shed current in steps, then hand to 5 V */
			if (p->set_curr_ma > 500) {
				unsigned int n = max(500U,
						     p->set_curr_ma - 250U);

				if (!pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, n))
					p->set_curr_ma = n;
			} else {
				pps_exit(p, PPS_EXIT_REASON_VBAT_MAX);
			}
			return;
		}

		stall_due = pps_stall_polls && p->vbus_mv > 7000 &&
			p->ibat_ma < 100 && !lifting &&
			p->stall_count >= pps_stall_polls - 1;
		if (stall_due &&
		    (!charging || !pps_cp_enable || !p->buck_off ||
		     !pps_cp_is_engaged() || p->set_curr_ma < p->target_curr_ma ||
		     erhai_otg_charge_inhibited())) {
			pps_exit(p, PPS_EXIT_REASON_STALL);
			return;
		}

		/*
		 * current servo: the ADSP fills the pack up to the ICL/FCC
		 * grant; we nudge PPS curr to the input target, never yank.
		 * Not in TAPER: that state only sheds current until the exit.
		 */
		if (charging && p->set_curr_ma < p->target_curr_ma) {
			unsigned int n = min(p->set_curr_ma + 250U,
					     p->target_curr_ma);

			if (!pps_usb_set(PPS_PROP_USB_SET_PPS_CURR, n))
				p->set_curr_ma = n;
		}

		/*
		 * CP 2:1 direct-charge: the vendor's PPS + virtual_cp recipe
		 * (pps_cp_step()).  The engine's collapse/soc/temp/vbat exits drop
		 * the pump via pps_exit BEFORE the 5 V revert.  Pump off at runtime
		 * (pps_cp_enable=0) or the API gone: hand back to the buck.  TAPER
		 * stays on the buck: once vbat has reached CV the pump is not
		 * re-entered, or it re-lifts every time the pack dips below CV
		 * (lab, full charge: 473 of 537 taper polls with the pump on).
		 */
		if (erhai_otg_charge_inhibited()) {
			/* bypass / max_soc: the pump would charge straight
			 * through the ADSP inhibit; the buck obeys it */
			if (!p->inhibit_held)
				pr_info("erhai_pps: charging inhibited by policy - pump off, buck holds the pack\n");
			p->inhibit_held = true;
			rc = pps_cp_release(p, "inhibited", false);
		} else if (pps_cp_enable && charging) {
			if (p->inhibit_held)
				pr_info("erhai_pps: charge inhibit released - pump allowed\n");
			p->inhibit_held = false;
			rc = pps_cp_step(p, stall_due, &input_proven);
		} else {
			rc = pps_cp_release(p, charging ? "disabled" : "taper", false);
		}
		if (rc) {
			pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
			return;
		}
		if (pps_pack_stalled(p, lifting, input_proven)) {
			pps_exit(p, PPS_EXIT_REASON_STALL);
			return;
		}
		p->charg_ticks++;
		if (p->charg_ticks < pps_log_ticks)
			pr_info("erhai_pps: %s vbus %d mV vbat %d mV ibat %d mA soc %d%% t %dC set %u mV curr %u mA cp %s%s buck %s\n",
				charging ? "charging" : "taper",
				p->vbus_mv, p->vbat_mv, p->ibat_ma, p->soc,
				p->temp_c, p->set_volt_mv, p->set_curr_ma,
				pps_cp_is_engaged() ? "on" : "off",
				p->slave_since ? "+slave" : "",
				p->buck_off ? "off" : "on");
		return;
	}
	default:
		return;
	}
}

/*
 * The guard's backstop, run after every poll whatever path pps_poll() took:
 * a suspended buck must always have an engaged pump that was fed within the
 * 1000 ms watchdog, or be inside the entry window.  Otherwise hand the plug
 * back to the buck now (c3 run 1: an early return left the buck suspended
 * with no pump for 5.5 minutes).
 */
static void pps_cp_backstop(struct erhai_pps *p)
{
	bool stuck;

	if (p->state == PPS_EXIT || !p->buck_off)
		return;
	if (pps_cp_is_engaged())
		stuck = time_after(jiffies, p->cp_fed_at + msecs_to_jiffies(1000));
	else
		stuck = !p->cp_lift_since ||
			time_after(jiffies, p->cp_lift_since +
				   msecs_to_jiffies(pps_cp_lift_ms + 1000));
	if (!stuck)
		return;
	pr_warn("erhai_pps: CP backstop: buck suspended without a working pump - resuming the buck\n");
	if (pps_cp_release(p, "backstop", true))
		pps_exit(p, PPS_EXIT_REASON_SET_FAIL);
}

/* one tracepoint sample per poll while a session is up; chip reads only
 * happen when the event is enabled */
static void pps_trace_sample(struct erhai_pps *p)
{
	const struct erhai_pps_sc_api *a;
	struct erhai_pps_trace_sample s = {
		.state		= pps_state_names[p->state],
		.adsp_vbus_mv	= p->vbus_mv,
		.set_volt_mv	= p->set_volt_mv,
		.set_curr_ma	= p->set_curr_ma,
		.vbat_mv	= p->vbat_mv,
		.ibat_ma	= p->ibat_ma,
		.soc		= p->soc,
		.temp_c		= p->temp_c,
		.buck_off	= p->buck_off,
		.chip_vbus_mv	= -1,
		.chip_vbat_mv	= -1,
		.chip_ibus_ma	= -1,
		.r06		= -1,
		.r07		= -1,
		.slave_ibus_ma	= -1,
	};
	const struct erhai_pps_slave_api *sl;
	u8 r06, r07;

	if (!trace_erhai_pps_sample_enabled() || p->state == PPS_IDLE)
		return;
	a = pps_sc_cp_get();
	if (a) {
		s.cp = a->cp_engaged();
		if (a->snapshot(&s.chip_vbus_mv, &s.chip_vbat_mv,
				&s.chip_ibus_ma))
			s.chip_vbus_mv = s.chip_vbat_mv = s.chip_ibus_ma = -1;
		if (!pps_sc_regs(&r06, &r07)) {
			s.r06 = r06;
			s.r07 = r07;
		}
		sl = pps_slave_get();
		if (sl)
			s.slave_on = sl->state(&s.slave_ibus_ma);
	}
	trace_erhai_pps_sample(&s);
}

/* A freezable queue is the last I/O barrier. PREPARE must not allow
 * freezing a host-owned pump/watchdog, or an uncertain handoff. */
static u64 pps_sleep_phase(u64 token)
{
	return token & PPS_SLEEP_PHASE_MASK;
}

static u64 pps_sleep_set_phase(u64 token, enum pps_sleep_phase phase)
{
	return (token & ~PPS_SLEEP_PHASE_MASK) | phase;
}

static void pps_sleep_kick(struct erhai_pps *p)
{
	if (!READ_ONCE(p->stopping))
		mod_delayed_work(system_freezable_wq, &p->work, 0);
}

/* Called with pps_lock. These states have not started the host's
 * elevated transaction, or completed its checked physical handoff.
 * No GPIO, I2C, GLINK or serial VOOC ownership change on this path. */
static bool pps_sleep_host_clean(struct erhai_pps *p)
{
	return !p->host_charge_owned && !p->pd9v_reserved &&
	       !p->buck_off && !p->adc_held &&
	       !p->cp_lift_since && !p->slave_since &&
	       !p->set_volt_mv && !p->set_curr_ma &&
	       (p->state == PPS_IDLE || p->state == PPS_ARMED ||
		p->state == PPS_NEGOTIATE);
}

/* Worker-only slow path: ordinary, checked PPS exit. No forced fixed-PD
 * rollback and no new writes when source identity/serial ownership is
 * already ambiguous. The existing transport cannot guarantee a physical
 * cable won't change mid-call; revalidate before publishing evidence. */
static void pps_sleep_work(struct erhai_pps *p, u64 request)
{
	u64 epoch, after;
	bool clean = pps_sleep_host_clean(p);

	if (!clean && !p->pd9v_reserved && p->state >= PPS_RAMP &&
	    p->state <= PPS_EXIT && p->session_epoch_valid &&
	    !pps_charge_epoch(&epoch) && epoch && epoch == p->session_epoch &&
	    !pps_sc_delivering() && !pps_sc_identifying() &&
	    (u64)atomic64_read_acquire(&p->sleep_gate) == request &&
	    time_before(jiffies, READ_ONCE(p->sleep_deadline))) {
		if (p->state == PPS_EXIT)
			pps_finish_exit(p);
		else
			pps_exit(p, PPS_EXIT_REASON_SLEEP);
		clean = pps_sleep_host_clean(p) &&
			!pps_charge_epoch(&after) && epoch == after;
	}
	if (clean && p->state != PPS_IDLE)
		pps_enter(p, PPS_IDLE, "suspend-parked");

	/* A timed-out request can finish an ordinary exit, but it cannot
	 * certify a newer attempt. The notifier owns CLAIMED. */
	atomic64_cmpxchg(&p->sleep_gate, request,
			 pps_sleep_set_phase(request, clean ? PPS_SLEEP_READY :
							 PPS_SLEEP_BLOCKED));
	wake_up_all(&p->sleep_wait);
}

static void pps_ws(struct work_struct *work)
{
	struct erhai_pps *p = container_of(to_delayed_work(work),
					   struct erhai_pps, work);
	bool fast;
	u64 token;

	mutex_lock(&pps_lock);
	if (READ_ONCE(p->stopping))
		goto parked;
	token = atomic64_read_acquire(&p->sleep_gate);
	if (pps_sleep_phase(token) == PPS_SLEEP_REQUESTED) {
		pps_sleep_work(p, token);
		if (pps_sleep_phase(atomic64_read(&p->sleep_gate)) != PPS_SLEEP_OPEN)
			goto parked;
		/* Request timed out; finish/retry ordinary EXIT while awake. */
		goto requeue;
	}
	if (pps_sleep_phase(token) != PPS_SLEEP_OPEN)
		goto parked;
	pps_poll(p);
	pps_cp_backstop(p);
	pps_trace_sample(p);
requeue:
	fast = pps_cp_is_engaged() || p->cp_lift_since;
	mutex_unlock(&pps_lock);
	/* while the charge pump is engaged (or being entered), poll at the
	 * REG_09 watchdog feed interval (must stay under the SC8547A 1000 ms
	 * window); otherwise the normal telemetry cadence is fine.  A dropped
	 * poll = a watchdog expiry self-clears REG_07, so this can only slow the
	 * CP down, never strand it. */
	if (!READ_ONCE(p->stopping) &&
	    pps_sleep_phase(atomic64_read(&p->sleep_gate)) == PPS_SLEEP_OPEN)
		queue_delayed_work(system_freezable_wq, &p->work,
				   msecs_to_jiffies(fast ? pps_cp_feed_ms : pps_poll_ms));
	return;
parked:
	mutex_unlock(&pps_lock);
}

/* PM notifier is never a charger owner and never waits on pps_lock.
 * The only bounded wait is the worker's generation-tagged evidence. */
static int pps_sleep_prepare(struct erhai_pps *p)
{
	u64 open = atomic64_read(&p->sleep_gate), request, ready, blocked, claim;
	unsigned long left;

	if (READ_ONCE(p->stopping) || pps_sleep_phase(open) != PPS_SLEEP_OPEN)
		return -EAGAIN;
	request = pps_sleep_set_phase(open + (1ULL << PPS_SLEEP_PHASE_BITS),
				      PPS_SLEEP_REQUESTED);
	ready = pps_sleep_set_phase(request, PPS_SLEEP_READY);
	blocked = pps_sleep_set_phase(request, PPS_SLEEP_BLOCKED);
	claim = pps_sleep_set_phase(request, PPS_SLEEP_CLAIMED);

	/* Try the idle path before asking the worker to make a round-trip. */
	if (mutex_trylock(&pps_lock)) {
		if (pps_sleep_host_clean(p)) {
			if (p->state != PPS_IDLE)
				pps_enter(p, PPS_IDLE, "suspend-parked");
			atomic64_set(&p->sleep_gate, claim);
			mutex_unlock(&pps_lock);
			return 0;
		}
		if (p->pd9v_reserved) {
			mutex_unlock(&pps_lock);
			return -EAGAIN;
		}
		mutex_unlock(&pps_lock);
	}
	WRITE_ONCE(p->sleep_deadline, jiffies + msecs_to_jiffies(PPS_SLEEP_BUDGET_MS));
	atomic64_set_release(&p->sleep_gate, request);
	pps_sleep_kick(p);
	left = wait_event_timeout(p->sleep_wait,
			(u64)atomic64_read(&p->sleep_gate) == ready ||
			(u64)atomic64_read(&p->sleep_gate) == blocked,
			msecs_to_jiffies(PPS_SLEEP_BUDGET_MS));
	if (left && time_before_eq(jiffies, READ_ONCE(p->sleep_deadline)) &&
	    (u64)atomic64_cmpxchg(&p->sleep_gate, ready, claim) == ready)
		return 0;

	/* This notifier's own veto does not receive robust-chain POST.
	 * Reopen only our gate; a late worker cannot publish against it. */
	atomic64_set(&p->sleep_gate, pps_sleep_set_phase(request, PPS_SLEEP_OPEN));
	pps_sleep_kick(p);
	pr_warn_ratelimited("erhai_pps: suspend deferred; host handoff not confirmed\n");
	return -EAGAIN;
}

static int pps_pm_notify(struct notifier_block *nb, unsigned long action,
			 void *unused)
{
	struct erhai_pps *p = container_of(nb, struct erhai_pps, pm_nb);
	u64 gate;

	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		return notifier_from_errno(pps_sleep_prepare(p));
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		gate = atomic64_read(&p->sleep_gate);
		if (pps_sleep_phase(gate) == PPS_SLEEP_CLAIMED) {
			atomic64_set(&p->sleep_gate,
				     pps_sleep_set_phase(gate, PPS_SLEEP_OPEN));
			pps_sleep_kick(p);
		}
		break;
	default:
		break;
	}
	return NOTIFY_OK;
}

/* ---- debugfs ---- */
static int pps_state_show(struct seq_file *s, void *v)
{
	struct erhai_pps *p = s->private;

	seq_printf(s, "pps_enable %d\nstate %s\nlast_exit %s\n",
		   pps_enable, pps_state_names[p->state],
		   p->last_reason ?: "-");
	seq_printf(s, "pd9v %s icl %u mA\n",
		   p->pd9v == PD9_ACTIVE ? "on" : p->pd9v == PD9_WAIT_CONTRACT ? "pending" :
		   p->pd9v == PD9_RESTORE ? "restoring" : p->pd9v == PD9_LOCKED ? "unverified" :
		   p->pd9v < 0 ? "done" : "-", p->pd9v_icl_ma);
	seq_printf(s, "set volt %u mV curr %u mA target %u mA\n",
		   p->set_volt_mv, p->set_curr_ma, p->target_curr_ma);
	if (p->state > PPS_IDLE)
		seq_printf(s, "read vbus %d mV vbat %d mV ibat %d mA soc %d%% t %d C\n",
			   p->vbus_mv, p->vbat_mv, p->ibat_ma, p->soc,
			   p->temp_c);
	seq_printf(s, "sessions %llu entries %u exits %u cp %s (eng %u drop %u attempts %u) buck %s\n",
		   p->sessions, p->entries, p->exits,
		   pps_cp_is_engaged() ? "on" : "off",
		   p->cp_engages, p->cp_drops, p->cp_rearms,
		   p->buck_off ? "suspended" : "on");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(pps_state);

static ssize_t pps_cmd_write(struct file *f, const char __user *ubuf,
			     size_t count, loff_t *off)
{
	struct erhai_pps *p = f->private_data;
	char buf[32];
	ssize_t n;

	n = simple_write_to_buffer(buf, sizeof(buf) - 1, off, ubuf, count);
	if (n < 0)
		return n;
	buf[n] = '\0';

	mutex_lock(&pps_lock);
	if (READ_ONCE(p->stopping) ||
	    pps_sleep_phase(atomic64_read(&p->sleep_gate)) != PPS_SLEEP_OPEN) {
		mutex_unlock(&pps_lock);
		return -EBUSY;
	}
	if (strncmp(buf, "start", 5) == 0) {
		if (p->state == PPS_IDLE)
			pps_enter(p, PPS_ARMED, "manual");
	} else if (strncmp(buf, "stop", 4) == 0) {
		pps_exit(p, PPS_EXIT_REASON_FORCED);
	}
	mutex_unlock(&pps_lock);
	return n;
}

static const struct file_operations pps_cmd_fops = {
	.open	= simple_open,
	.write	= pps_cmd_write,
	.llseek	= noop_llseek,
};

static int __init erhai_pps_init(void)
{
	struct erhai_pps *p;
	int ret;

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->state = PPS_IDLE;
	INIT_DELAYED_WORK(&p->work, pps_ws);
	atomic64_set(&p->sleep_gate, PPS_SLEEP_OPEN);
	init_waitqueue_head(&p->sleep_wait);
	p->pm_nb.notifier_call = pps_pm_notify;
	ret = register_pm_notifier(&p->pm_nb);
	if (ret) {
		kfree(p);
		return ret;
	}
	g_pps = p;

	p->debugfs = debugfs_create_dir("erhai_pps", NULL);
	debugfs_create_file("state", 0444, p->debugfs, p, &pps_state_fops);
	debugfs_create_file("cmd", 0200, p->debugfs, p, &pps_cmd_fops);
	/* the engine polls even before the ADSP is up (returns cleanly) */
	queue_delayed_work(system_freezable_wq, &p->work, msecs_to_jiffies(5000));

	pr_info("erhai_pps: PPS host engine loaded (poll %u ms, target %u mV/%u mA, FCC %u mA, soc<=%u%%)\n",
		pps_poll_ms, pps_target_volt_mv, pps_target_curr_ma, pps_fcc_ma,
		pps_soc_stop);
	return 0;
}

static void __exit erhai_pps_exit(void)
{
	struct erhai_pps *p = g_pps;

	if (!p)
		return;
	/* Do not synchronize delayed work while holding the lock that
	 * the work must acquire. Prevent a racing self-requeue first. */
	unregister_pm_notifier(&p->pm_nb);
	WRITE_ONCE(p->stopping, true);
	cancel_delayed_work_sync(&p->work);
	mutex_lock(&pps_lock);
	if (p->pd9v_reserved) {
		/* An uncertain elevated contract must never unblock CP enables.
		 * Attempt one conservative 5V return, retaining reservation
		 * until the SC attach worker confirms physical detach. */
		if (p->pd9v != PD9_LOCKED) {
			pps_pd9v_restore(p, "module unloading");
			pps_pd9v_restore_poll(p);
		}
		if (p->pd9v_reserved)
			pr_warn("erhai_pps: unload retains fixed-PD reservation until confirmed detach\n");
	}
	if (p->state != PPS_IDLE) {
		if (!pps_cp_drop() && !pps_verify_both_pumps_off()) {
			if (pps_revert(p))
				pr_err("erhai_pps: unload with 5 V cleanup unconfirmed\n");
		}
		else
			pr_err("erhai_pps: unload with CP stop unconfirmed; no buck handoff\n");
	}
	if (p->adc_held)
		pps_sc_adc_hold(false);
	mutex_unlock(&pps_lock);
	debugfs_remove_recursive(p->debugfs);
	kfree(p);
	g_pps = NULL;
}

module_init(erhai_pps_init);
module_exit(erhai_pps_exit);

MODULE_DESCRIPTION("erhai (OnePlus Pad 3) ADSP PPS fast-charge host engine");
MODULE_LICENSE("GPL");

