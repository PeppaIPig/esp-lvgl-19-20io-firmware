/*
 * This file is part of the MicroPython project, http://micropython.org/
 *
 * ESP32-S3 / ESP32 Hardware Quadrature Encoder & Counter based on PCNT
 */

#include <string.h>

#include "py/mpprint.h"
#include "py/runtime.h"
#include "mphalport.h"
#include "modmachine.h"

#if MICROPY_PY_MACHINE_PCNT || MICROPY_PY_MACHINE_ENCODER

#include "freertos/FreeRTOS.h"
#include "rom/gpio.h"
#include "driver/gpio.h"
#include "driver/pcnt.h"
#include "soc/soc.h"
#include "soc/pcnt_struct.h"
#include "hal/pcnt_ll.h"
#include "esp_err.h"

#include "machine_encoder.h"

extern const mp_obj_type_t machine_pin_type;
gpio_num_t machine_pin_get_id(mp_obj_t pin_in);

#define GET_INT mp_obj_get_int_truncated

static pcnt_isr_handle_t pcnt_isr_handle = NULL;
static mp_pcnt_obj_t *pcnts[PCNT_UNIT_MAX] = { NULL };
static portMUX_TYPE pcnt_spinlock = portMUX_INITIALIZER_UNLOCKED;

#define check_esp_err(x) do { esp_err_t _err = (x); if (_err != ESP_OK) { mp_raise_msg_varg(&mp_type_RuntimeError, MP_ERROR_TEXT("PCNT error 0x%x"), _err); } } while (0)

static bool is_valid_pcnt_gpio(int pin) {
    return (pin >= 0) && (pin < GPIO_NUM_MAX) && GPIO_IS_VALID_GPIO((gpio_num_t)pin);
}

static void check_pcnt_active(mp_pcnt_obj_t *self) {
    if (self == NULL || self->unit < 0 || self->unit >= PCNT_UNIT_MAX || pcnts[self->unit] != self) {
        mp_raise_ValueError(MP_ERROR_TEXT("PCNT unit deinitialized"));
    }
}

static void IRAM_ATTR pcnt_intr_handler(void *arg) {
    (void)arg;
    uint32_t intr_status = PCNT.int_st.val;
    for (int id = 0; id < PCNT_UNIT_MAX; ++id) {
        if (intr_status & BIT(id)) {
            uint32_t evt = 0;
            pcnt_get_event_status(id, &evt);

            mp_pcnt_obj_t *self = NULL;
            mp_obj_t cb_roll_over = MP_OBJ_NULL;
            mp_obj_t cb_roll_under = MP_OBJ_NULL;
            mp_obj_t cb_match = MP_OBJ_NULL;
            mp_obj_t cb_zero = MP_OBJ_NULL;

            portENTER_CRITICAL_ISR(&pcnt_spinlock);
            self = pcnts[id];
            if (self != NULL && self->unit == id) {
                self->event_status = evt;
                if (evt & PCNT_EVT_H_LIM) {
                    self->counter += INT16_ROLL;
                    self->counter_accum += INT16_ROLL;
                    cb_roll_over = self->handler_roll_over;
                } else if (evt & PCNT_EVT_L_LIM) {
                    self->counter -= INT16_ROLL;
                    self->counter_accum -= INT16_ROLL;
                    cb_roll_under = self->handler_roll_under;
                }
                if (evt & (PCNT_EVT_THRES_1 | PCNT_EVT_THRES_0)) {
                    if (self->counter_accum == self->counter_match) {
                        cb_match = self->handler_match;
                    }
                }
                if (evt & PCNT_EVT_ZERO) {
                    if (self->counter == 0) {
                        cb_zero = self->handler_zero;
                    }
                }
            } else {
                self = NULL;
            }
            portEXIT_CRITICAL_ISR(&pcnt_spinlock);

            if (self != NULL) {
                bool woke = false;
                if (cb_roll_over != MP_OBJ_NULL) {
                    mp_sched_schedule(cb_roll_over, MP_OBJ_FROM_PTR(self));
                    woke = true;
                }
                if (cb_roll_under != MP_OBJ_NULL) {
                    mp_sched_schedule(cb_roll_under, MP_OBJ_FROM_PTR(self));
                    woke = true;
                }
                if (cb_match != MP_OBJ_NULL) {
                    mp_sched_schedule(cb_match, MP_OBJ_FROM_PTR(self));
                    woke = true;
                }
                if (cb_zero != MP_OBJ_NULL) {
                    mp_sched_schedule(cb_zero, MP_OBJ_FROM_PTR(self));
                    woke = true;
                }
                if (woke) {
                    mp_hal_wake_main_task_from_isr();
                }
            }
        }
    }
    PCNT.int_clr.val = intr_status;
}

static void register_isr_handler(void) {
    if (pcnt_isr_handle == NULL) {
        check_esp_err(pcnt_isr_register(pcnt_intr_handler, (void *)0, (int)0, &pcnt_isr_handle));
        if (pcnt_isr_handle == NULL) {
            mp_raise_msg(&mp_type_Exception, MP_ERROR_TEXT("PCNT wrap interrupt registration failed"));
        }
        PCNT.int_clr.val = PCNT.int_st.val;
    }
}

static int pin_or_int(const mp_obj_t arg) {
    if (mp_obj_is_small_int(arg)) {
        return MP_OBJ_SMALL_INT_VALUE(arg);
    }
    return (int)machine_pin_get_id(arg);
}

// 1 / 80MHz = 12.5ns
static int32_t ns_to_filter(mp_int_t ns) {
    if (ns <= 0) {
        return 0;
    }
    int64_t cycles = ((int64_t)ns * (APB_CLK_FREQ / 1000000) + 500) / 1000;
    if (cycles > FILTER_MAX) {
        return FILTER_MAX;
    }
    return (int32_t)cycles;
}

#define filter_to_ns(filter) ((int32_t)(filter) * 1000 / (APB_CLK_FREQ / 1000000))

static uint16_t get_filter_value_ns(pcnt_unit_t unit) {
    uint16_t value;
    check_esp_err(pcnt_get_filter_value(unit, &value));
    return (uint16_t)filter_to_ns(value);
}

static void set_filter_value(pcnt_unit_t unit, int32_t value) {
    if (value < 0) {
        value = 0;
    } else if (value > FILTER_MAX) {
        value = FILTER_MAX;
    }
    check_esp_err(pcnt_set_filter_value(unit, (uint16_t)value));
    if (value > 0) {
        check_esp_err(pcnt_filter_enable(unit));
    } else {
        check_esp_err(pcnt_filter_disable(unit));
    }
}

static void pcnt_hw_stop_unit(pcnt_unit_t unit) {
    pcnt_intr_disable(unit);
    pcnt_counter_pause(unit);
    pcnt_event_disable(unit, PCNT_EVT_H_LIM);
    pcnt_event_disable(unit, PCNT_EVT_L_LIM);
    pcnt_event_disable(unit, PCNT_EVT_THRES_1);
    pcnt_event_disable(unit, PCNT_EVT_THRES_0);
    pcnt_event_disable(unit, PCNT_EVT_ZERO);
    PCNT.int_clr.val = BIT(unit);
}

static void pcnt_deinit(mp_pcnt_obj_t *self) {
    if (self == NULL) {
        return;
    }

    int unit = self->unit;
    if (unit < 0 || unit >= PCNT_UNIT_MAX) {
        portENTER_CRITICAL(&pcnt_spinlock);
        self->unit = -1;
        self->handler_match = MP_OBJ_NULL;
        self->handler_zero = MP_OBJ_NULL;
        self->handler_roll_over = MP_OBJ_NULL;
        self->handler_roll_under = MP_OBJ_NULL;
        portEXIT_CRITICAL(&pcnt_spinlock);
        return;
    }

    bool owns_unit = false;
    portENTER_CRITICAL(&pcnt_spinlock);
    if (pcnts[unit] == self) {
        owns_unit = true;
        pcnts[unit] = NULL;
    }
    self->unit = -1;
    self->handler_match = MP_OBJ_NULL;
    self->handler_zero = MP_OBJ_NULL;
    self->handler_roll_over = MP_OBJ_NULL;
    self->handler_roll_under = MP_OBJ_NULL;
    portEXIT_CRITICAL(&pcnt_spinlock);

    if (owns_unit) {
        pcnt_hw_stop_unit((pcnt_unit_t)unit);
    }
}

static void set_filter_and_start(mp_pcnt_obj_t *self, int unit) {
    register_isr_handler();

    esp_err_t err = pcnt_event_enable((pcnt_unit_t)unit, PCNT_EVT_H_LIM);
    if (err == ESP_OK) {
        err = pcnt_event_enable((pcnt_unit_t)unit, PCNT_EVT_L_LIM);
    }
    if (err != ESP_OK) {
        pcnt_hw_stop_unit((pcnt_unit_t)unit);
        check_esp_err(err);
    }

    set_filter_value((pcnt_unit_t)unit, self->filter);

    err = pcnt_counter_pause((pcnt_unit_t)unit);
    if (err == ESP_OK) {
        err = pcnt_counter_clear((pcnt_unit_t)unit);
    }
    if (err != ESP_OK) {
        pcnt_hw_stop_unit((pcnt_unit_t)unit);
        check_esp_err(err);
    }

    PCNT.int_clr.val = BIT(unit);

    portENTER_CRITICAL(&pcnt_spinlock);
    self->counter_accum = 0;
    self->counter = 0;
    self->event_status = 0;
    self->unit = unit;
    pcnts[unit] = self;
    portEXIT_CRITICAL(&pcnt_spinlock);

    err = pcnt_intr_enable((pcnt_unit_t)unit);
    if (err == ESP_OK) {
        err = pcnt_counter_resume((pcnt_unit_t)unit);
    }
    if (err != ESP_OK) {
        pcnt_deinit(self);
        check_esp_err(err);
    }
}

void machine_encoder_deinit_all(void) {
    for (int id = 0; id < PCNT_UNIT_MAX; ++id) {
        mp_pcnt_obj_t *obj = NULL;
        portENTER_CRITICAL(&pcnt_spinlock);
        obj = pcnts[id];
        portEXIT_CRITICAL(&pcnt_spinlock);
        if (obj != NULL) {
            pcnt_deinit(obj);
        }
    }
    if (pcnt_isr_handle != NULL) {
        pcnt_isr_unregister(pcnt_isr_handle);
        pcnt_isr_handle = NULL;
    }
}

static mp_obj_t machine_PCNT_deinit(mp_obj_t self_obj) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(self_obj);
    pcnt_deinit(self);
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_PCNT_deinit_obj, machine_PCNT_deinit);

static mp_obj_t machine_PCNT_filter(size_t n_args, const mp_obj_t *args) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    check_pcnt_active(self);

    mp_int_t new_ns = 0;
    if (n_args > 1) {
        new_ns = mp_obj_get_int(args[1]);
        if (new_ns < 0) {
            mp_raise_ValueError(MP_ERROR_TEXT("filter_ns must be >= 0"));
        }
    }

    uint16_t value = get_filter_value_ns((pcnt_unit_t)self->unit);
    if (n_args > 1) {
        int32_t cycles = ns_to_filter(new_ns);
        set_filter_value((pcnt_unit_t)self->unit, cycles);
        self->filter = cycles;
    }
    return MP_OBJ_NEW_SMALL_INT(value);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(machine_PCNT_filter_obj, 1, 2, machine_PCNT_filter);

static mp_obj_t machine_PCNT_count(size_t n_args, const mp_obj_t *args) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(args[0]);
    check_pcnt_active(self);

    counter_t new_counter = 0;
    if (n_args > 1) {
        new_counter = GET_INT(args[1]);
    }

    check_esp_err(pcnt_intr_disable((pcnt_unit_t)self->unit));

    int16_t count = 0;
    counter_t counter = 0;
    esp_err_t err = pcnt_get_counter_value((pcnt_unit_t)self->unit, &count);
    if (err == ESP_OK && n_args > 1) {
        err = pcnt_counter_clear((pcnt_unit_t)self->unit);
        if (err == ESP_OK) {
            PCNT.int_clr.val = BIT(self->unit);
            portENTER_CRITICAL(&pcnt_spinlock);
            self->counter_accum = new_counter;
            self->counter = new_counter;
            portEXIT_CRITICAL(&pcnt_spinlock);
            count = 0;
            counter = new_counter;
        }
    } else if (err == ESP_OK) {
        portENTER_CRITICAL(&pcnt_spinlock);
        counter = self->counter;
        portEXIT_CRITICAL(&pcnt_spinlock);
    }

    esp_err_t en_err = pcnt_intr_enable((pcnt_unit_t)self->unit);
    check_esp_err(err);
    check_esp_err(en_err);

    return mp_obj_new_int_from_ll(counter + count);
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(machine_PCNT_count_obj, 1, 2, machine_PCNT_count);

static mp_obj_t machine_PCNT_pause(mp_obj_t self_obj) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(self_obj);
    check_pcnt_active(self);
    check_esp_err(pcnt_counter_pause((pcnt_unit_t)self->unit));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_PCNT_pause_obj, machine_PCNT_pause);

static mp_obj_t machine_PCNT_resume(mp_obj_t self_obj) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(self_obj);
    check_pcnt_active(self);
    check_esp_err(pcnt_counter_resume((pcnt_unit_t)self->unit));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_PCNT_resume_obj, machine_PCNT_resume);

static mp_obj_t machine_PCNT_id(mp_obj_t self_obj) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(self_obj);
    return MP_OBJ_NEW_SMALL_INT(self->unit);
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_PCNT_id_obj, machine_PCNT_id);

static mp_obj_t machine_PCNT_status(mp_obj_t self_obj) {
    mp_pcnt_obj_t *self = MP_OBJ_TO_PTR(self_obj);
    check_pcnt_active(self);
    return MP_OBJ_NEW_SMALL_INT(self->event_status);
}
static MP_DEFINE_CONST_FUN_OBJ_1(machine_PCNT_status_obj, machine_PCNT_status);

#define COMMON_METHODS \
    { MP_ROM_QSTR(MP_QSTR_deinit), MP_ROM_PTR(&machine_PCNT_deinit_obj) }, \
    { MP_ROM_QSTR(MP_QSTR___del__), MP_ROM_PTR(&machine_PCNT_deinit_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_value), MP_ROM_PTR(&machine_PCNT_count_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_filter_ns), MP_ROM_PTR(&machine_PCNT_filter_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_pause), MP_ROM_PTR(&machine_PCNT_pause_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_resume), MP_ROM_PTR(&machine_PCNT_resume_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_id), MP_ROM_PTR(&machine_PCNT_id_obj) }, \
    { MP_ROM_QSTR(MP_QSTR_status), MP_ROM_PTR(&machine_PCNT_status_obj) }

#define COMMON_CONSTANTS \
    { MP_ROM_QSTR(MP_QSTR_IRQ_ZERO), MP_ROM_INT(PCNT_EVT_ZERO) }, \
    { MP_ROM_QSTR(MP_QSTR_IRQ_ROLL_OVER), MP_ROM_INT(PCNT_EVT_H_LIM) }, \
    { MP_ROM_QSTR(MP_QSTR_IRQ_ROLL_UNDER), MP_ROM_INT(PCNT_EVT_L_LIM) }, \
    { MP_ROM_QSTR(MP_QSTR_IRQ_MATCH), MP_ROM_INT(PCNT_EVT_THRES_1) }

static int pcnt_parse_unit_arg(mp_obj_t unit_obj) {
    int unit = mp_obj_get_int(unit_obj);
    if (unit < 0 || unit >= PCNT_UNIT_MAX) {
        mp_raise_msg_varg(&mp_type_ValueError, MP_ERROR_TEXT("id must be from 0 to %d"), PCNT_UNIT_MAX - 1);
    }
    return unit;
}

static int32_t pcnt_parse_filter_arg(mp_obj_t filter_obj) {
    if (filter_obj == MP_OBJ_NULL) {
        return 0;
    }
    mp_int_t ns = mp_obj_get_int(filter_obj);
    if (ns < 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("filter_ns must be >= 0"));
    }
    return ns_to_filter(ns);
}

static void pcnt_release_existing_unit(int unit) {
    mp_pcnt_obj_t *old_obj = NULL;
    portENTER_CRITICAL(&pcnt_spinlock);
    old_obj = pcnts[unit];
    portEXIT_CRITICAL(&pcnt_spinlock);
    if (old_obj != NULL) {
        pcnt_deinit(old_obj);
    }
}

static mp_pcnt_obj_t *pcnt_alloc_obj(const mp_obj_type_t *type) {
    mp_pcnt_obj_t *self = m_new_obj_with_finaliser(mp_pcnt_obj_t);
    memset(self, 0, sizeof(*self));
    self->base.type = type;
    self->unit = -1;
    self->aPinNumber = PCNT_PIN_NOT_USED;
    self->bPinNumber = PCNT_PIN_NOT_USED;
    self->handler_match = MP_OBJ_NULL;
    self->handler_zero = MP_OBJ_NULL;
    self->handler_roll_over = MP_OBJ_NULL;
    self->handler_roll_under = MP_OBJ_NULL;
    return self;
}

// =================================================================
// class Counter
// =================================================================
static mp_obj_t machine_Counter_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *args) {
    mp_arg_check_num(n_args, n_kw, 1, 4, true);

    int unit = pcnt_parse_unit_arg(args[0]);

    // 1. 纯软件校验阶段：不修改 pcnts[unit] 也不触碰硬件寄存器
    enum { ARG_src, ARG_direction, ARG_edge, ARG_filter_ns };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_src, MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_direction, MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_edge, MP_ARG_KW_ONLY | MP_ARG_INT, {.u_int = RISING} },
        { MP_QSTR_filter_ns, MP_ARG_KW_ONLY | MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
    };

    mp_map_t kw_args;
    mp_map_init_fixed_table(&kw_args, n_kw, args + n_args);

    mp_arg_val_t parsed[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, args + 1, &kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, parsed);

    if (parsed[ARG_src].u_obj == MP_OBJ_NULL) {
        mp_raise_ValueError(MP_ERROR_TEXT("src"));
    }
    int a_pin = pin_or_int(parsed[ARG_src].u_obj);
    if (!is_valid_pcnt_gpio(a_pin)) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid src pin"));
    }

    int b_pin = COUNTER_UP;
    mp_obj_t direction = parsed[ARG_direction].u_obj;
    if (direction != MP_OBJ_NULL) {
        if (mp_obj_is_type(direction, &machine_pin_type) || mp_obj_is_small_int(direction)) {
            b_pin = pin_or_int(direction);
        } else {
            b_pin = mp_obj_get_int(direction);
        }
        if (b_pin >= 0) {
            if (!is_valid_pcnt_gpio(b_pin) || b_pin == a_pin) {
                mp_raise_ValueError(MP_ERROR_TEXT("invalid direction pin"));
            }
        } else if (b_pin != COUNTER_UP && b_pin != COUNTER_DOWN && b_pin != PCNT_PIN_NOT_USED) {
            mp_raise_ValueError(MP_ERROR_TEXT("invalid direction"));
        }
    }

    int edge = parsed[ARG_edge].u_int;
    if (edge <= 0 || (edge & ~(RISING | FALLING)) != 0) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid edge"));
    }

    int32_t filter_cycles = pcnt_parse_filter_arg(parsed[ARG_filter_ns].u_obj);

    // 2. 分配带 finaliser 的新对象（此处若触发 GC 会先安全回收不可达旧对象）
    mp_pcnt_obj_t *self = pcnt_alloc_obj(type);
    self->aPinNumber = a_pin;
    self->bPinNumber = b_pin;
    self->edge = (enum edge_bit_mask)edge;
    self->filter = filter_cycles;
    self->phases = 0;

    // 3. 所有软件校验通过，安全释放同 unit 仍在占用的旧对象并接管
    pcnt_release_existing_unit(unit);

    // 4. 配置硬件寄存器并启动计数器
    pcnt_config_t r_enc_config = {0};
    r_enc_config.unit = (pcnt_unit_t)unit;
    r_enc_config.counter_h_lim = INT16_ROLL;
    r_enc_config.counter_l_lim = -INT16_ROLL;

    r_enc_config.channel = PCNT_CHANNEL_0;
    r_enc_config.pos_mode = (self->edge & RISING) ? PCNT_COUNT_INC : PCNT_COUNT_DIS;
    r_enc_config.neg_mode = (self->edge & FALLING) ? PCNT_COUNT_INC : PCNT_COUNT_DIS;
    r_enc_config.pulse_gpio_num = self->aPinNumber;
    r_enc_config.ctrl_gpio_num = (self->bPinNumber >= 0) ? self->bPinNumber : PCNT_PIN_NOT_USED;

    if (self->bPinNumber == COUNTER_UP || self->bPinNumber < 0) {
        r_enc_config.lctrl_mode = PCNT_MODE_KEEP;
        r_enc_config.hctrl_mode = PCNT_MODE_REVERSE;
    } else {
        r_enc_config.lctrl_mode = PCNT_MODE_REVERSE;
        r_enc_config.hctrl_mode = PCNT_MODE_KEEP;
    }

    esp_err_t err = pcnt_unit_config(&r_enc_config);
    if (err == ESP_OK) {
        r_enc_config.channel = PCNT_CHANNEL_1;
        r_enc_config.lctrl_mode = PCNT_MODE_DISABLE;
        r_enc_config.hctrl_mode = PCNT_MODE_DISABLE;
        r_enc_config.pos_mode = PCNT_COUNT_DIS;
        r_enc_config.neg_mode = PCNT_COUNT_DIS;
        r_enc_config.ctrl_gpio_num = PCNT_PIN_NOT_USED;
        err = pcnt_unit_config(&r_enc_config);
    }
    if (err != ESP_OK) {
        pcnt_hw_stop_unit((pcnt_unit_t)unit);
        check_esp_err(err);
    }

    set_filter_and_start(self, unit);

    return MP_OBJ_FROM_PTR(self);
}

static const mp_rom_map_elem_t machine_Counter_locals_dict_table[] = {
    COMMON_METHODS,
    COMMON_CONSTANTS,
    { MP_ROM_QSTR(MP_QSTR_RISING), MP_ROM_INT(RISING) },
    { MP_ROM_QSTR(MP_QSTR_FALLING), MP_ROM_INT(FALLING) },
    { MP_ROM_QSTR(MP_QSTR_UP), MP_ROM_INT(COUNTER_UP) },
    { MP_ROM_QSTR(MP_QSTR_DOWN), MP_ROM_INT(COUNTER_DOWN) },
};
static MP_DEFINE_CONST_DICT(machine_Counter_locals_dict, machine_Counter_locals_dict_table);

const mp_obj_type_t machine_Counter_type = {
    { &mp_type_type },
    .name = MP_QSTR_Counter,
    .make_new = machine_Counter_make_new,
    .locals_dict = (mp_obj_dict_t *)&machine_Counter_locals_dict,
};

// =================================================================
// class Encoder
// =================================================================
static mp_obj_t machine_Encoder_make_new(const mp_obj_type_t *type, size_t n_args, size_t n_kw, const mp_obj_t *args) {
    mp_arg_check_num(n_args, n_kw, 1, 5, true);

    int unit = pcnt_parse_unit_arg(args[0]);

    // 1. 纯软件校验阶段：不修改 pcnts[unit] 也不触碰硬件寄存器
    enum { ARG_phase_a, ARG_phase_b, ARG_phases, ARG_x124, ARG_filter_ns };
    static const mp_arg_t allowed_args[] = {
        { MP_QSTR_phase_a, MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_phase_b, MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
        { MP_QSTR_phases, MP_ARG_KW_ONLY | MP_ARG_INT, {.u_int = -1} },
        { MP_QSTR_x124, MP_ARG_KW_ONLY | MP_ARG_INT, {.u_int = -1} },
        { MP_QSTR_filter_ns, MP_ARG_KW_ONLY | MP_ARG_OBJ, {.u_obj = MP_OBJ_NULL} },
    };

    mp_map_t kw_args;
    mp_map_init_fixed_table(&kw_args, n_kw, args + n_args);

    mp_arg_val_t parsed[MP_ARRAY_SIZE(allowed_args)];
    mp_arg_parse_all(n_args - 1, args + 1, &kw_args, MP_ARRAY_SIZE(allowed_args), allowed_args, parsed);

    if (parsed[ARG_phase_a].u_obj == MP_OBJ_NULL) {
        mp_raise_ValueError(MP_ERROR_TEXT("phase_a required"));
    }
    int a_pin = pin_or_int(parsed[ARG_phase_a].u_obj);
    if (!is_valid_pcnt_gpio(a_pin)) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid phase_a pin"));
    }

    if (parsed[ARG_phase_b].u_obj == MP_OBJ_NULL) {
        mp_raise_ValueError(MP_ERROR_TEXT("phase_b required"));
    }
    int b_pin = pin_or_int(parsed[ARG_phase_b].u_obj);
    if (!is_valid_pcnt_gpio(b_pin)) {
        mp_raise_ValueError(MP_ERROR_TEXT("invalid phase_b pin"));
    }

    if (a_pin == b_pin) {
        mp_raise_ValueError(MP_ERROR_TEXT("phase_a and phase_b must be different"));
    }

    int phases = 4; // Default 4x quadrature
    int p_phases = parsed[ARG_phases].u_int;
    int p_x124 = parsed[ARG_x124].u_int;
    if (p_phases != -1) {
        if (p_phases != 1 && p_phases != 2 && p_phases != 4) {
            mp_raise_ValueError(MP_ERROR_TEXT("phases must be 1, 2, or 4"));
        }
        phases = p_phases;
    }
    if (p_x124 != -1) {
        if (p_x124 != 1 && p_x124 != 2 && p_x124 != 4) {
            mp_raise_ValueError(MP_ERROR_TEXT("phases must be 1, 2, or 4"));
        }
        if (p_phases == -1) {
            phases = p_x124;
        }
    }

    int32_t filter_cycles = pcnt_parse_filter_arg(parsed[ARG_filter_ns].u_obj);

    // 2. 分配带 finaliser 的新对象（此处若触发 GC 会先安全回收不可达旧对象）
    mp_pcnt_obj_t *self = pcnt_alloc_obj(type);
    self->aPinNumber = a_pin;
    self->bPinNumber = b_pin;
    self->phases = (int8_t)phases;
    self->filter = filter_cycles;

    // 3. 所有软件校验通过，安全释放同 unit 仍在占用的旧对象并接管
    pcnt_release_existing_unit(unit);

    // 4. 配置硬件寄存器并启动正交编码器
    pcnt_config_t r_enc_config = {0};
    r_enc_config.unit = (pcnt_unit_t)unit;
    r_enc_config.channel = PCNT_CHANNEL_0;
    r_enc_config.pulse_gpio_num = self->aPinNumber;
    r_enc_config.ctrl_gpio_num = self->bPinNumber;

    r_enc_config.pos_mode = PCNT_COUNT_INC;
    r_enc_config.neg_mode = (self->phases != 1) ? PCNT_COUNT_DEC : PCNT_COUNT_DIS;
    r_enc_config.lctrl_mode = PCNT_MODE_KEEP;
    r_enc_config.hctrl_mode = PCNT_MODE_REVERSE;

    r_enc_config.counter_h_lim = INT16_ROLL;
    r_enc_config.counter_l_lim = -INT16_ROLL;

    esp_err_t err = pcnt_unit_config(&r_enc_config);
    if (err == ESP_OK) {
        if (self->phases == 4) {
            // Full quadrature: configure Channel 1 with swapped pins
            r_enc_config.channel = PCNT_CHANNEL_1;
            r_enc_config.pulse_gpio_num = self->bPinNumber;
            r_enc_config.ctrl_gpio_num = self->aPinNumber;
            r_enc_config.pos_mode = PCNT_COUNT_INC;
            r_enc_config.neg_mode = PCNT_COUNT_DEC;
            r_enc_config.lctrl_mode = PCNT_MODE_REVERSE;
            r_enc_config.hctrl_mode = PCNT_MODE_KEEP;
            err = pcnt_unit_config(&r_enc_config);
        } else {
            r_enc_config.channel = PCNT_CHANNEL_1;
            r_enc_config.pos_mode = PCNT_COUNT_DIS;
            r_enc_config.neg_mode = PCNT_COUNT_DIS;
            r_enc_config.lctrl_mode = PCNT_MODE_DISABLE;
            r_enc_config.hctrl_mode = PCNT_MODE_DISABLE;
            err = pcnt_unit_config(&r_enc_config);
        }
    }
    if (err != ESP_OK) {
        pcnt_hw_stop_unit((pcnt_unit_t)unit);
        check_esp_err(err);
    }

    set_filter_and_start(self, unit);

    return MP_OBJ_FROM_PTR(self);
}

static const mp_rom_map_elem_t machine_Encoder_locals_dict_table[] = {
    COMMON_METHODS,
    COMMON_CONSTANTS
};
static MP_DEFINE_CONST_DICT(machine_Encoder_locals_dict, machine_Encoder_locals_dict_table);

const mp_obj_type_t machine_Encoder_type = {
    { &mp_type_type },
    .name = MP_QSTR_Encoder,
    .make_new = machine_Encoder_make_new,
    .locals_dict = (mp_obj_dict_t *)&machine_Encoder_locals_dict,
};

#endif // MICROPY_PY_MACHINE_PCNT || MICROPY_PY_MACHINE_ENCODER
