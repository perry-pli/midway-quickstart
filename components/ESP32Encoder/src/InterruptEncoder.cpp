/*
 * InterruptEncoder.cpp
 *
 *  Created on: Oct 8, 2020
 *      Author: hephaestus
 */
#include "InterruptEncoder.h"
#ifdef ARDUINO
void IRAM_ATTR encoderAISR(void * arg) {
	InterruptEncoder* object=(InterruptEncoder*)arg;
	long start = micros();
	long duration=start - object->microsLastA;
	if (duration >= US_DEBOUNCE) {
		object->microsLastA = start;
		object->microsTimeBetweenTicks=duration;
		object->aState = digitalRead(object->apin);
		object->bState = digitalRead(object->bpin);
		if (object->aState == object->bState)
			object->count = object->count + 1;
		else
			object->count = object->count - 1;
	}
}
InterruptEncoder::InterruptEncoder() {}
InterruptEncoder::~InterruptEncoder() {
	if(attached)
		detachInterrupt(digitalPinToInterrupt(apin));
}
int64_t  InterruptEncoder::read() {
	return count*2;
}
void InterruptEncoder::attach(int aPinNum, int bPinNum) {
	if(attached)
		return;
	apin = aPinNum;
	bpin = bPinNum;
    // only enable internal pull-up for pins that support it (ESP32: 0..33)
+	auto pin_supports_internal_pull = [](int p){ return (p >= 0 && p <= 33); };
+	if (pin_supports_internal_pull(apin)) {
+		pinMode(apin, INPUT_PULLUP);
+	} else {
+		// input-only pad (34..39) — expect external pull resistor
+		pinMode(apin, INPUT);
+	}
+	if (pin_supports_internal_pull(bpin)) {
+		pinMode(bpin, INPUT_PULLUP);
+	} else {
+		pinMode(bpin, INPUT);
+	}
	attachInterruptArg(digitalPinToInterrupt(apin), encoderAISR,this, CHANGE);
}
#else
#include <freertos/FreeRTOS.h>
#include <driver/gpio.h>
#include <esp_timer.h>

#define micros() esp_timer_get_time()
#define digitalRead(pin) gpio_get_level((gpio_num_t)pin)

static void IRAM_ATTR encoderAISR(void * arg) {
    InterruptEncoder * object = (InterruptEncoder *)arg;
    long start = micros();
    long duration = start - object->microsLastA;
    if (duration >= US_DEBOUNCE) {
        object->microsLastA = start;
        object->microsTimeBetweenTicks = duration;
        object->aState = digitalRead(object->apin);
        object->bState = digitalRead(object->bpin);
        if (object->aState == object->bState)
            object->count = object->count + 1;
        else
            object->count = object->count - 1;
    }
}
InterruptEncoder::InterruptEncoder() {}
InterruptEncoder::~InterruptEncoder() {
    if (attached) {
        gpio_isr_handler_remove((gpio_num_t)apin);
        gpio_uninstall_isr_service();
    }
}
int64_t InterruptEncoder::read() { return count * 2; }
void InterruptEncoder::attach(int aPinNum, int bPinNum) {
    if (attached)
        return;
    apin = aPinNum;
    bpin = bPinNum;

    gpio_reset_pin((gpio_num_t)apin);
    gpio_set_direction((gpio_num_t)apin, GPIO_MODE_INPUT);
    // gpio_set_level was mistakenly used here to set pull mode. Use pull APIs
    // and avoid enabling internal pull-ups on input-only pads (GPIO34-39).
    auto pin_supports_internal_pull = [](int p){ return (p >= 0 && p <= (int)GPIO_NUM_33); };
    if (pin_supports_internal_pull(apin)) {
        gpio_pullup_en((gpio_num_t)apin);
    }
 //   gpio_set_level((gpio_num_t)apin, GPIO_PULLUP_ONLY);
    gpio_set_intr_type((gpio_num_t)apin, GPIO_INTR_ANYEDGE);

    gpio_install_isr_service(0);
    gpio_isr_handler_add((gpio_num_t)apin, encoderAISR, (void *)this);
}
#endif
