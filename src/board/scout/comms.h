#pragma once

// Scout: the SoM's side of sleep, as control requests 0x70 to 0x76 (the SoM's userspace driver).
// Only built with -DSCOUT. Requests carry two 16-bit values and no data, so the config is
// set one value at a time and armed with a CRC of all of them.

int scout_control(const ControlPacket_t *req, uint8_t *resp) {
  int resp_len = 0;
  scout_request_seen();
  switch (req->request) {
    case SCOUT_REQ_SET:
      if (req->param1 < SCOUT_KEY_COUNT) {
        scout_next_cfg.v[req->param1] = req->param2;
      }
      break;
    case SCOUT_REQ_ARM: {
      bool ok = (req->param1 == SCOUT_ARM_MAGIC) && (req->param2 == scout_config_crc(&scout_next_cfg));
      if (ok) {
        scout_armed_cfg = scout_next_cfg;
        scout_config_clamp(&scout_armed_cfg);
        scout_armed_until_s = scout_bkp.clock_s + SCOUT_ARM_TTL_S;   // 10 minutes, and no lapse once the GPIO is low
      }
      resp[0] = ok ? 1U : 0U;
      resp_len = 1;
      break;
    }
    case SCOUT_REQ_DISARM:
      scout_armed_until_s = 0U;
      break;
    case SCOUT_REQ_BOOT_OK:
      // The SoM's software is up: no boot guard for this wake. A new sleep clears it
      scout_boot_ok();
      break;
    case SCOUT_REQ_STATUS: {
      COMPILE_TIME_ASSERT(sizeof(scout_status_t) <= USBPACKET_MAX_SIZE);
      scout_status_t st;
      scout_config_t c;
      scout_current_config(&c);
      st.version = SCOUT_PROTO_VERSION;
      st.reason = scout_bkp.reason;
      st.flags = (uint8_t)(scout_bkp.flags | (scout_armed() ? SCOUT_ST_ARMED : 0U));
      st.reset_count = scout_bkp.reset_count;
      st.seq = scout_bkp.seq;
      st.now_s = scout_bkp.clock_s;
      st.woke_at_s = scout_bkp.woke_at_s;
      st.slept_s = scout_bkp.slept_s;
      st.wake_mv = scout_bkp.wake_mv;
      st.min_mv = scout_bkp.min_mv;
      st.max_mv = scout_bkp.max_mv;
      st.timer_skips = scout_bkp.timer_skips;
      st.bursts = scout_bkp.bursts;
      st.voltage_mv = (uint16_t)MIN(current_board->read_voltage_mV(), 0xFFFFU);
      // the day's cap can block steps with the level still 0: shown as 1
      st.step_backoff = (scout_bkp.clock_s < scout_bkp.hist.until_s) ? (uint8_t)MAX(scout_bkp.hist.level, 1U) : 0U;
      // saturates: 255 means 255 s or more (the TTL is 600 s)
      st.arm_ttl_s = scout_armed() ? (uint8_t)MIN((scout_armed_until_s > scout_bkp.clock_s) ? (scout_armed_until_s - scout_bkp.clock_s) : 1U, 0xFFU) : 0U;
      for (uint32_t i = 0U; i < SCOUT_KEY_COUNT; i++) {
        st.config[i] = c.v[i];
      }
      (void)memcpy(resp, (uint8_t *)&st, sizeof(st));
      resp_len = (int)sizeof(st);
      break;
    }
    case SCOUT_REQ_INFO: {
      COMPILE_TIME_ASSERT(sizeof(scout_info_t) <= USBPACKET_MAX_SIZE);
      scout_info_t info;
      (void)memset(&info, 0, sizeof(info));
      info.version = SCOUT_PROTO_VERSION;
      info.rekicks = scout_bkp.kick.rekicks;
      info.som_on_s = scout_bkp.kick.som_on_s;
      info.fault = scout_bkp.fault;
      info.fault_wakes = scout_bkp.fault_wakes;
      info.current_ma = (uint16_t)MIN(current_board->read_current_mA(), 0xFFFFU);
      info.stops = scout_bkp.stops;
      info.hw_type = hw_type;
      info.features = SCOUT_FEATURES;
      (void)memcpy(resp, (uint8_t *)&info, sizeof(info));
      resp_len = (int)sizeof(info);
      break;
    }
    case SCOUT_REQ_READINGS: {
      uint32_t off = (uint32_t)req->param1 * SCOUT_PAGE_SIZE;
      if (off < sizeof(scout_readings_t)) {
        uint32_t n = MIN(sizeof(scout_readings_t) - off, SCOUT_PAGE_SIZE);
        (void)memcpy(resp, &((const uint8_t *)&scout_bkp.rd)[off], n);
        resp_len = (int)n;
      }
      break;
    }
    default:
      break;
  }
  return resp_len;
}
