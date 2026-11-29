#ifndef _ANNIBALE_MODEM_POLL_INC_
#define _ANNIBALE_MODEM_POLL_INC_

/*
 * The kernel's own QMI clients of the modem: the first queries once each service is online, the LOC
 * registration and the bounded LOC probe. With bb=1 CommCenter's clients own UIM, DMS, NAS, WDS and WMS
 * through the baseband bridge: here only LOC is asked, and the operating mode is read (never set) once
 * DMS is online and on each "poll" written to /dev/annibale-modem.
 *
 * Included by bsd/dev/annibale/annibale_modem.c, which polls it every 20 ticks under modem_lock.
 */

static void
modem_qmi_poll_services(void)
{
	if (modem_bb_arg != 0) {
		if (qmi_slots[SLOT_DMS].online && !qmi_slots[SLOT_DMS].queried &&
		    modem_qmi_send(SLOT_DMS, QMI_DMS_GET_OPERATING_MODE, NULL, 0) == 0) {
			qmi_slots[SLOT_DMS].queried = true;
		}
		goto loc;       /* the bridge's clients own these services */
	}
	if (qmi_slots[SLOT_UIM].online && !qmi_slots[SLOT_UIM].queried) {
		static const uint8_t uim_ev_tlvs[] = { 0x01, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00 };
		(void)modem_qmi_send(SLOT_UIM, QMI_UIM_EVENT_REG, uim_ev_tlvs, sizeof(uim_ev_tlvs));
		(void)modem_qmi_send(SLOT_UIM, QMI_UIM_GET_SLOTS_STATUS, NULL, 0);
		if (modem_qmi_send(SLOT_UIM, QMI_UIM_GET_CARD_STATUS, NULL, 0) == 0) {
			qmi_slots[SLOT_UIM].queried = true;
		}
	}
	if (qmi_slots[SLOT_DMS].online && !qmi_slots[SLOT_DMS].queried &&
	    modem_tick >= dms_retry_at_tick &&
	    modem_qmi_send(SLOT_DMS, QMI_DMS_GET_OPERATING_MODE, NULL, 0) == 0) {
		qmi_slots[SLOT_DMS].queried = true;
	}
	if (qmi_slots[SLOT_NAS].online && !qmi_slots[SLOT_NAS].queried &&
	    modem_qmi_send(SLOT_NAS, QMI_NAS_GET_SERVING_SYSTEM, NULL, 0) == 0) {
		qmi_slots[SLOT_NAS].queried = true;
		modem_qmi_send(SLOT_NAS, QMI_NAS_GET_SIG_INFO, NULL, 0);
	}
	if (qmi_slots[SLOT_WDS].online && !qmi_slots[SLOT_WDS].queried &&
	    modem_status.reg_state == 1 && wds_data_wanted) {
		static const uint8_t start_tlvs[] = { 0x19, 0x01, 0x00, 0x04 };
		static const uint8_t rt_tlvs[] = { 0x10, 0x04, 0x00, 0x10, 0x23, 0x00, 0x00 };

		if (modem_qmi_send(SLOT_WDS, QMI_WDS_START_NET_IF, start_tlvs, sizeof(start_tlvs)) == 0) {
			qmi_slots[SLOT_WDS].queried = true;
			modem_qmi_send(SLOT_WDS, QMI_WDS_GET_RUNTIME_SETTINGS, rt_tlvs, sizeof(rt_tlvs));
		}
	}
	if (qmi_slots[SLOT_WMS].online && !qmi_slots[SLOT_WMS].queried) {
		static const uint8_t wms_tlvs[] = { 0x10, 0x01, 0x00, 0x01 };
		if (modem_qmi_send(SLOT_WMS, QMI_WMS_EVENT_REPORT, wms_tlvs, sizeof(wms_tlvs)) == 0) {
			qmi_slots[SLOT_WMS].queried = true;
		}
	}
loc:
	if (qmi_slots[SLOT_LOC].online && !qmi_slots[SLOT_LOC].queried) {
		static const uint8_t loc_fields_tlvs[] = { 0x01, 0x02, 0x00, 0x21, 0x00 };
		static const uint8_t loc_rev_tlvs[] = { 0x01, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00 };
		(void)modem_qmi_send(SLOT_LOC, QMI_LOC_GET_SUPPORTED_MSGS, NULL, 0);
		(void)modem_qmi_send(SLOT_LOC, QMI_LOC_GET_SUPPORTED_FIELDS, loc_fields_tlvs, sizeof(loc_fields_tlvs));
		if (modem_qmi_send(SLOT_LOC, QMI_LOC_INFORM_CLIENT_REV, loc_rev_tlvs, sizeof(loc_rev_tlvs)) == 0) {
			qmi_slots[SLOT_LOC].queried = true;
			printf("annibale-modem: QMI LOC querying msgs/fields(0x21) + INFORM_CLIENT_REV=2\n");
		}
	}
	if (qmi_slots[SLOT_LOC].online && loc_reg_ok && !loc_probe_started) {
		if (modem_qmi_send(SLOT_LOC, QMI_LOC_START, loc_start_tlvs, sizeof(loc_start_tlvs)) == 0) {
			loc_probe_started = true;
			loc_stop_tick = modem_tick + 600u;
			printf("annibale-modem: QMI LOC probe START (15s bounded)\n");
		}
	}
}

#endif /* _ANNIBALE_MODEM_POLL_INC_ */
