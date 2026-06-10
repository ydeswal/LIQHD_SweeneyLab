//functions used throughout code
//======================================================================================
// ONE-PAIR / TWO-SENSOR VERSION WITH RAW-DETECTION FALLBACK
// Keeps original LIQ event logic: touch onset = lick, release = duration,
// 3 licks within 1 sec = bout start, no lick for bout_cutoff ms = bout end.
//======================================================================================

void reset_total_LN() {
  for (int k = 0; k < 36; k++) total_LN[k] = 0;
}

//======================================================================================

void reset_variables() {
  // Do not reset pair_raw_calibrated here; this function can run after each time bin.
  for (int k = 0; k < 36; k++) {
    LickNumber[k] = 0;
    LickDuration[k] = 0;
    BoutNumber[k] = 0;
    BoutDuration[k] = 0;
    BoutLickNumber[k] = 0;
    BoutLickDuration[k] = 0;
    BoutLickDuration_bytime[k] = 0;
    LickFrequency[k] = 0;
    ILI[k] = 0;
    Elapsedtime[k] = 0;
    lick_bout_countdown[k] = 0;
    bout_timer[k] = 0;
    bout_start_timer[k] = 0;
    in_bout[k] = false;
    licking[k] = false;
    time_now[k] = 0;
    last_lick_time[k] = 0;
  }
}

//======================================================================================

int pair_electrode_for_index(int pair_index) {
  if (pair_index == 0) return LEFT_ELECTRODE;
  return RIGHT_ELECTRODE;
}

//======================================================================================

int read_sensor_delta(uint8_t electrode) {
  return cap.baselineData(electrode) - cap.filteredData(electrode);
}

//======================================================================================

void calibrate_pair_sensors() {
  if (!use_raw_delta_detection) return;

  if (serial_sensor_debug) {
    Serial.println();
    Serial.println("RAW calibration starting. Do NOT touch wires/copper/sippers...");
  }

  delay(raw_calibration_delay_ms);

  long sums[2] = {0, 0};
  for (int sample = 0; sample < raw_calibration_samples; sample++) {
    sums[0] += read_sensor_delta(LEFT_ELECTRODE);
    sums[1] += read_sensor_delta(RIGHT_ELECTRODE);
    delay(10);
  }

  pair_idle_delta[0] = int(sums[0] / raw_calibration_samples);
  pair_idle_delta[1] = int(sums[1] / raw_calibration_samples);

  for (int i = 0; i < 2; i++) {
    pair_raw_state[i] = false;
    pair_on_counter[i] = 0;
    pair_off_counter[i] = 0;
  }

  pair_raw_calibrated = true;

  if (serial_sensor_debug) {
    Serial.print("RAW idle left E"); Serial.print(LEFT_ELECTRODE);
    Serial.print(" = "); Serial.println(pair_idle_delta[0]);
    Serial.print("RAW idle right E"); Serial.print(RIGHT_ELECTRODE);
    Serial.print(" = "); Serial.println(pair_idle_delta[1]);
    Serial.println("RAW calibration done.");
  }
}

//======================================================================================

uint16_t get_pair_touched_bits_raw() {
  if (!pair_raw_calibrated) calibrate_pair_sensors();

  uint16_t touched_bits = 0;

  for (int pair_index = 0; pair_index < 2; pair_index++) {
    uint8_t electrode = pair_electrode_for_index(pair_index);
    int now_delta = read_sensor_delta(electrode);
    int change = now_delta - pair_idle_delta[pair_index];
    int magnitude = raw_use_absolute_change ? abs(change) : change;

    if (!pair_raw_state[pair_index]) {
      if (magnitude >= raw_touch_threshold) pair_on_counter[pair_index]++;
      else pair_on_counter[pair_index] = 0;

      if (pair_on_counter[pair_index] >= raw_required_consecutive_reads) {
        pair_raw_state[pair_index] = true;
        pair_off_counter[pair_index] = 0;
      }
    } else {
      if (magnitude <= raw_release_threshold) pair_off_counter[pair_index]++;
      else pair_off_counter[pair_index] = 0;

      if (pair_off_counter[pair_index] >= raw_required_consecutive_releases) {
        pair_raw_state[pair_index] = false;
        pair_on_counter[pair_index] = 0;
      }
    }

    if (pair_raw_state[pair_index]) touched_bits |= _BV(electrode);

    if (serial_sensor_debug && millis() - last_serial_sensor_debug_ms >= (unsigned long)serial_debug_interval_ms) {
      Serial.print(pair_index == 0 ? "LEFT" : "RIGHT");
      Serial.print(" E"); Serial.print(electrode);
      Serial.print(" nowDelta="); Serial.print(now_delta);
      Serial.print(" idle="); Serial.print(pair_idle_delta[pair_index]);
      Serial.print(" change="); Serial.print(change);
      Serial.print(" mag="); Serial.print(magnitude);
      Serial.print(" state="); Serial.print(pair_raw_state[pair_index] ? "TOUCH" : "off");
      Serial.print("  ");
    }
  }

  if (serial_sensor_debug && millis() - last_serial_sensor_debug_ms >= (unsigned long)serial_debug_interval_ms) {
    Serial.println();
    last_serial_sensor_debug_ms = millis();
  }

  return touched_bits;
}

//======================================================================================

void handle_one_sipper(uint8_t electrode, int k, uint16_t touched_bits) {
  if ((touched_bits & _BV(electrode)) && !licking[k]) {
    cal_timer = millis();
    time_now[k] = millis();
    licking[k] = true;
    LickNumber[k] += 1;
    lick_bout_countdown[k] += 1;

    if (serial_sensor_debug) {
      Serial.print(k == 0 ? "LEFT" : "RIGHT");
      Serial.print(" LICK COUNTED. Current bin licks=");
      Serial.println(LickNumber[k]);
    }

    if (lick_bout_countdown[k] == 1) bout_start_timer[k] = millis();

    if (lick_bout_countdown[k] == 3 && millis() - bout_start_timer[k] <= 1000) {
      BoutNumber[k] += 1;
      BoutLickNumber[k] += 2;
      bout_timer[k] = millis();
      in_bout[k] = true;
    }

    if (in_bout[k]) {
      BoutLickNumber[k] += 1;
      bout_timer[k] = millis();
    }
  }

  if (!(touched_bits & _BV(electrode)) && licking[k]) {
    last_lick_time[k] = millis();
    Elapsedtime[k] = millis() - time_now[k];
    LickDuration[k] = LickDuration[k] + Elapsedtime[k];
    BoutLickDuration[k] = BoutLickDuration[k] + Elapsedtime[k];

    if (in_bout[k] && lick_bout_countdown[k] == 3) BoutLickDuration_bytime[k] = BoutLickDuration[k];
    if (in_bout[k] && lick_bout_countdown[k] != 3) BoutLickDuration_bytime[k] += Elapsedtime[k];

    licking[k] = false;
  }
}

//======================================================================================

void Record_Licks() {
  if (use_raw_delta_detection) currtouched1 = get_pair_touched_bits_raw();
  else currtouched1 = cap.touched();

  handle_one_sipper(LEFT_ELECTRODE, 0, currtouched1);
  handle_one_sipper(RIGHT_ELECTRODE, 1, currtouched1);

  lasttouched1 = currtouched1;

  for (int k = 0; k < ACTIVE_SIPPER_COUNT; k++) {
    if (lick_bout_countdown[k] <= 2 && millis() - bout_start_timer[k] >= 1000) {
      bout_start_timer[k] = 0;
      lick_bout_countdown[k] = 0;
      if (log_by_bout) {
        BoutLickNumber[k] = 0;
        BoutLickDuration[k] = 0;
      }
    }

    if (lick_bout_countdown[k] >= 3 && millis() - bout_timer[k] >= bout_cutoff) {
      in_bout[k] = false;

      if (log_by_bout) {
        BoutDuration[k] = last_lick_time[k] - bout_start_timer[k];
        if (BoutDuration[k] > 0) LickFrequency[k] = float(BoutLickNumber[k]) / (float(BoutDuration[k]) / 1000.0);
        else LickFrequency[k] = 0;
        if (BoutLickNumber[k] > 0) ILI[k] = (float(BoutDuration[k]) - float(BoutLickDuration[k])) / float(BoutLickNumber[k]);
        else ILI[k] = 0;

        write_to_file_by_bout(k);
        calc_total_LN();

        BoutDuration[k] = 0;
        BoutLickNumber[k] = 0;
        BoutLickDuration[k] = 0;
        BoutLickDuration_bytime[k] = 0;
      }

      if (log_by_time) BoutDuration[k] = BoutDuration[k] + (last_lick_time[k] - bout_start_timer[k]);

      bout_start_timer[k] = 0;
      lick_bout_countdown[k] = 0;
    }
  }
}

//======================================================================================

void update_sippers() {
  for (int k = 0; k < ACTIVE_SIPPER_COUNT; k++) {
    if (licking[k]) {
      Elapsedtime[k] = millis() - time_now[k];
      LickDuration[k] = LickDuration[k] + Elapsedtime[k];
      if (in_bout[k]) {
        BoutLickDuration[k] = BoutLickDuration[k] + Elapsedtime[k];
        BoutLickDuration_bytime[k] = BoutLickDuration_bytime[k] + Elapsedtime[k];
      }
    }
    if (in_bout[k]) BoutDuration[k] = BoutDuration[k] + (millis() - bout_start_timer[k]);
  }
}

//======================================================================================

void reset_time_now() {
  for (int k = 0; k < ACTIVE_SIPPER_COUNT; k++) {
    time_now[k] = millis();
    if (in_bout[k]) bout_start_timer[k] = last_lick_time[k];
  }
}

//======================================================================================

void calc_total_LN() {
  if (log_by_time) {
    for (int k = 0; k < ACTIVE_SIPPER_COUNT; k++) total_LN[k] = total_LN[k] + LickNumber[k];
  }
  if (log_by_bout) {
    for (int k = 0; k < ACTIVE_SIPPER_COUNT; k++) total_LN[k] = LickNumber[k];
  }
}

//======================================================================================

void wait(unsigned long ms) {
  unsigned long X = millis();
  while (millis() < X + ms) {}
}

//======================================================================================

void set_defaults() {
  default_lights_on = lights_on;
  default_lights_off = lights_off;
  default_touch_threshold = touch_threshold;
  default_release_threshold = release_threshold;
  default_LOG_INTERVAL = LOG_INTERVAL;
  dafault_SYNC_INTERVAL = SYNC_INTERVAL;
  default_auto_cal = auto_cal;
  default_auto_cal_time = auto_cal_time;
  default_auto_cal_sec_since_last_lick = auto_cal_sec_since_last_lick;
}

//======================================================================================

void auto_calibration() {
  if (auto_cal) {
    unsigned long temp_cal_time = 1000UL * auto_cal_sec_since_last_lick;
    unsigned long temp_cal_timer = millis() - cal_timer;
    now = rtc.now();
    if (auto_cal_flag && now.hour() == auto_cal_time && temp_cal_timer > temp_cal_time) {
      auto_cal_flag = !auto_cal_flag;
      cap.begin(ACTIVE_MPR121_ADDRESS);
      set_sensor_settings();
      pair_raw_calibrated = false;
      calibrate_pair_sensors();
    }
    if (now.hour() != auto_cal_time) auto_cal_flag = true;
  }
}

//======================================================================================

void set_sensor_settings() {
  cap.setThresholds(touch_threshold, release_threshold);
  cap.writeRegister(MPR121_CONFIG1, sensor_charge_current);
  cap.writeRegister(MPR121_DEBOUNCE, debounce);

  cap.writeRegister(MPR121_MHDR, 1);
  cap.writeRegister(MPR121_NHDR, 10);
  cap.writeRegister(MPR121_NCLR, 1);
  cap.writeRegister(MPR121_FDLR, 2);

  cap.writeRegister(MPR121_MHDF, 1);
  cap.writeRegister(MPR121_NHDF, 5);
  cap.writeRegister(MPR121_NCLF, 3);
  cap.writeRegister(MPR121_FDLF, 1);

  cap.writeRegister(MPR121_NHDT, 1);
  cap.writeRegister(MPR121_NCLT, 5);
  cap.writeRegister(MPR121_FDLT, 1);
}
