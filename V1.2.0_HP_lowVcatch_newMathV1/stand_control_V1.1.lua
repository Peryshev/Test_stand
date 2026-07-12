-- Автоматизированный инженерный стенд Constant Power
-- ВЕРСИЯ 2 (DEEP DISCHARGE): EMA с фильтром персистенции и глубокой просадкой

local KP = 0.25
local KI = 0.12
local LOOP_RATE_MS = 66  

local SPIN_ARM_PWM = 1060 

local target_watts = 0
local controlled_pwm = 1000
local error_integral = 0
local base_pwm = 1000
local was_auto_active = false
local was_radio_lost = false  

-- === НАСТРОЙКИ ДЕТЕКЦИИ ПАДЕНИЯ (ГЛУБОКАЯ ВЫСАДКА) ===
local ema_v = 0
local ema_dv_dt = 0         
local last_v = 0
local alpha_v = 0.1         
local alpha_dv = 0.05       

local DROP_MULTIPLIER = 5.0 -- Скорость обвала должна быть в 5 раз хуже нормы
local MIN_DROP_RATE = 0.25  -- УЖЕСТОЧЕНО: Ждем жесткого падения (0.25 Вольт/сек)
local DT_SEC = LOOP_RATE_MS / 1000.0 

-- Фильтр настойчивости (чтобы просадить сильнее)
local drop_ticks = 0
local DROP_TICKS_REQUIRED = 4 -- Падение должно длиться 4 такта подряд (~250мс)

local is_dropping = false
local drop_start_time = 0
local GRAPH_DELAY_MS = 2000 -- УВЕЛИЧЕНО: Даем 2 секунды на прорисовку глубокого хвоста

function update()
    local rc_ok = rc and rc:has_valid_input()
    
    local ch2_thr   = 1000
    local ch5_auto  = 1000
    local ch8_arm   = 1000

    if rc_ok then
        was_radio_lost = false
        ch2_thr  = rc:get_pwm(2) or 1000
        ch5_auto = rc:get_pwm(5) or 1000
        ch8_arm  = rc:get_pwm(8) or 1000
    else
        if not was_radio_lost then
            if gcs then gcs:send_text(3, "Stand: RADIO LOST! MOTORS OFF") end
            was_radio_lost = true
        end
    end
    
    local is_armed = (arming and arming:is_armed()) or false
    local arm_status_num = is_armed and 1 or 0

    local volt = 0
    local current = 0
    if battery then
        volt    = battery:voltage(0) or 0
        current = battery:current_amps(0) or 0
    end
    local watts = volt * current

    -- === ЛОГИКА БЕЗОПАСНОСТИ ===
    if not is_armed or ch8_arm < 1500 then
        controlled_pwm = SPIN_ARM_PWM
        error_integral = 0
        was_auto_active = false
        target_watts = 0
        
        is_dropping = false
        drop_ticks = 0
        
        if SRV_Channels then
            SRV_Channels:set_output_pwm(94, 1000)
            SRV_Channels:set_output_pwm(95, 1000)
            SRV_Channels:set_output_pwm(96, 1000)
            SRV_Channels:set_output_pwm(97, 1000)
        end
        
        send_custom_telemetry(volt, current, watts, target_watts, 1000, ch5_auto, ch8_arm, arm_status_num, ch2_thr)
        return update, LOOP_RATE_MS
    end

    -- === РАБОЧИЙ РЕЖИМ ===
    local final_motor_pwm = 1000

    if ch5_auto > 1500 then
        if not was_auto_active then
            target_watts = watts
            base_pwm = math.floor(SPIN_ARM_PWM + (ch2_thr - 1000) * (2000 - SPIN_ARM_PWM) / 1000)
            error_integral = 0
            was_auto_active = true
            
            -- Инициализация фильтров
            ema_v = volt
            last_v = volt
            ema_dv_dt = 0
            is_dropping = false
            drop_ticks = 0
            
            if gcs then gcs:send_text(6, string.format("Stand: AUTO ON. Target: %.1fW", target_watts)) end
        end

        -- === БЛОК ПОИСКА ОБВАЛА (ЖЕСТКАЯ ПРОСАДКА) ===
        if not is_dropping and volt > 1.0 then 
            ema_v = ema_v + alpha_v * (volt - ema_v)
            
            local current_drop_rate = (last_v - ema_v) / DT_SEC
            last_v = ema_v
            
            if current_drop_rate > 0 and current_drop_rate < 0.05 then
                ema_dv_dt = ema_dv_dt + alpha_dv * (current_drop_rate - ema_dv_dt)
            end
            
            -- Проверка условий жесткого обвала
            if ema_dv_dt > 0.001 and current_drop_rate > (ema_dv_dt * DROP_MULTIPLIER) and current_drop_rate > MIN_DROP_RATE then
                drop_ticks = drop_ticks + 1
                
                -- Ждем 4 такта подтверждения, чтобы просадить банку глубже
                if drop_ticks >= DROP_TICKS_REQUIRED then
                    is_dropping = true
                    drop_start_time = millis()
                    if gcs then gcs:send_text(4, "DEEP KNEE DETECTED! Drawing 2s tail...") end
                end
            else
                -- Если падение замедлилось - сбрасываем счетчик (защита от ложных шумов)
                drop_ticks = 0
            end
        end

        -- === БЛОК ЗАДЕРЖКИ И ДИЗАРМА ===
        if is_dropping and (millis() - drop_start_time) > GRAPH_DELAY_MS then
            if gcs then gcs:send_text(3, "Stand: EXHAUSTED -> DISARMING!") end
            if arming then arming:disarm() end
        end

        local watt_error = target_watts - watts
        error_integral = error_integral + (watt_error * KI)
        if error_integral > 1000 then error_integral = 1000 end
        if error_integral < -1000 then error_integral = -1000 end

        local p_out = watt_error * KP
        controlled_pwm = base_pwm + p_out + error_integral

        if controlled_pwm > 2000 then controlled_pwm = 2000 end
        if controlled_pwm < SPIN_ARM_PWM then controlled_pwm = SPIN_ARM_PWM end
        final_motor_pwm = math.floor(controlled_pwm)
    else
        if was_auto_active then
            was_auto_active = false
            target_watts = 0
            if gcs then gcs:send_text(3, "Stand: AUTO OFF -> DISARMING!") end
            if arming then arming:disarm() end
            final_motor_pwm = 1000 
        else
            final_motor_pwm = math.floor(SPIN_ARM_PWM + (ch2_thr - 1000) * (2000 - SPIN_ARM_PWM) / 1000)
        end
    end

    if SRV_Channels then
        SRV_Channels:set_output_pwm(94, final_motor_pwm)
        SRV_Channels:set_output_pwm(95, final_motor_pwm)
        SRV_Channels:set_output_pwm(96, final_motor_pwm)
        SRV_Channels:set_output_pwm(97, final_motor_pwm)
    end

    send_custom_telemetry(volt, current, watts, target_watts, final_motor_pwm, ch5_auto, ch8_arm, arm_status_num, ch2_thr)
    return update, LOOP_RATE_MS
end

function send_custom_telemetry(v, a, w, target_w, pwm, c5, c8, arm_st, t_stick)
    if gcs then
        gcs:send_named_float("ST_Volt", v or 0)
        gcs:send_named_float("ST_Amp", a or 0)
        gcs:send_named_float("ST_Watt", w or 0)
        gcs:send_named_float("ST_WTarg", target_w or 0)
        gcs:send_named_float("ST_PWM", pwm or 1000)
    end
end

return update()