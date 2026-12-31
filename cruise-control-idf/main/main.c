/**
 * MCPWM basic config example
 */

#include <stdio.h>
#include "string.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "soc/rtc.h"
#include "driver/mcpwm.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "soc/mcpwm_periph.h"
#include "sdkconfig.h"

#include "pid.h"

#define CAP2_INT_EN BIT(29)  //Capture 2 interrupt bit
#define GPIO_CAP2_IN   15   //Set GPIO 26 as  CAP2
#define GPIO_INPUT_STICK_POWER  4 // Cruise Control on/off
#define GPIO_INPUT_PIN_SEL ((1ULL<<GPIO_INPUT_STICK_POWER))
#define ESP_INTR_FLAG_DEFAULT 0
#define GPIO_DASHLIGHT 2

/*
Pins in use. The SPI Master can use the GPIO mux, so feel free to change these if needed.
*/
#define GPIO_MOSI 23
#define GPIO_MISO 19
#define GPIO_SCLK 18
#define GPIO_CS_ADC 5
#define GPIO_CS_DAC 32
#define GPIO_TIMING 4

#ifdef CONFIG_IDF_TARGET_ESP32
#define SENDER_HOST HSPI_HOST
#define DMA_CHAN    2

#elif defined CONFIG_IDF_TARGET_ESP32S2BETA
#define SENDER_HOST SPI3_HOST
#define DMA_CHAN    SENDER_HOST
#endif

typedef struct {
    uint32_t capture_signal;
    mcpwm_capture_signal_t sel_cap_signal;
} capture;

xQueueHandle cap_queue;
spi_device_handle_t adc_spi_handle;
spi_device_handle_t dac_spi_handle;

struct pid_controller ctrldata;
my_pid_t pid;

// Control loop input,output and setpoint variables
float input = 0, output = 0;
float setpoint = 0;
uint32_t current_cap_value = 0;

// Control loop gains
float kp = 1, ki = 6.0, kd = 1.0;
float speed_pulse_factor = 0.924;

volatile bool cruise_control_state = false;
volatile uint32_t debounceTimeout = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

static mcpwm_dev_t *MCPWM[2] = {&MCPWM0, &MCPWM1};

static const float kApp2Scale = 0.50674f;
static const float kApp2Offset = -7.3594f;
static const uint16_t kDacMin = 0;
static const uint16_t kDacMax = 1023;

static void mcpwm_example_gpio_initialize(void)
{
    printf("initializing mcpwm gpio...\n");

    mcpwm_pin_config_t pin_config = {
        .mcpwm_cap2_in_num   = GPIO_CAP2_IN
    };
    mcpwm_set_pin(MCPWM_UNIT_0, &pin_config);

    gpio_pulldown_en(GPIO_CAP2_IN);    //Enable pull down on CAP2   signal
}

/**
 * @brief this is ISR handler function, here we check for interrupt that triggers rising edge on CAP0 signal and according take action
 */
static void IRAM_ATTR isr_handler(void)
{
    uint32_t mcpwm_intr_status;
    capture evt;
    mcpwm_intr_status = MCPWM[MCPWM_UNIT_0]->int_st.val; //Read interrupt status
    if (mcpwm_intr_status & CAP2_INT_EN) { //Check for interrupt on rising edge on CAP0 signal
        evt.capture_signal = mcpwm_capture_signal_get_value(MCPWM_UNIT_0, MCPWM_SELECT_CAP2); //get capture signal counter value
        evt.sel_cap_signal = MCPWM_SELECT_CAP2;
        xQueueSendFromISR(cap_queue, &evt, NULL);
    }
    MCPWM[MCPWM_UNIT_0]->int_clr.val = mcpwm_intr_status;
}

static void IRAM_ATTR gpio_isr_handler(void* arg)
{
    uint32_t gpio_num = (uint32_t) arg;
    portENTER_CRITICAL_ISR(&mux);
    switch(gpio_num) {
        case GPIO_INPUT_STICK_POWER: {
            if (xTaskGetTickCountFromISR()/portTICK_RATE_MS - debounceTimeout < 100){
                // ignore for debounce every change within 100ms
                break;
            }
            debounceTimeout = xTaskGetTickCountFromISR()/portTICK_RATE_MS;
            cruise_control_state = !cruise_control_state;
            gpio_set_level(GPIO_DASHLIGHT, cruise_control_state);
            setpoint = 0;
            break;
        }

        default: {

        }
    }
    portEXIT_CRITICAL_ISR(&mux);
}

/**
 * @brief Configure whole MCPWM module
 */
static void mcpwm_example_config()
{
    //1. mcpwm gpio initialization
    mcpwm_example_gpio_initialize();

    //7. Capture configuration
    //configure CAP2 signal to start capture counter on rising edge
    //In general practice you can connect Capture  to external signal, measure time between rising edge or falling edge and take action accordingly
    mcpwm_capture_enable(MCPWM_UNIT_0, MCPWM_SELECT_CAP2, MCPWM_POS_EDGE, 0);  //capture signal on rising edge, prescale = 0 i.e. 800,000,000 counts is equal to one second
    //enable interrupt, so each this a rising edge occurs interrupt is triggered
    MCPWM[MCPWM_UNIT_0]->int_ena.val = CAP2_INT_EN;  //Enable interrupt on CAP2 signal
    mcpwm_isr_register(MCPWM_UNIT_0, isr_handler, NULL, ESP_INTR_FLAG_IRAM, NULL);  //Set ISR Handler
}

/**
 * @brief Configure SPI
 */
static void spi_config()
{
    esp_err_t ret;

    //Configuration for the SPI bus
    spi_bus_config_t buscfg={
        .mosi_io_num=GPIO_MOSI,
        .miso_io_num=GPIO_MISO,
        .sclk_io_num=GPIO_SCLK,
        .quadwp_io_num=-1,
        .quadhd_io_num=-1
    };

    // SPI config for ADC
    spi_device_interface_config_t adcdevcfg={
        .command_bits=0,
        .address_bits=0,
        .dummy_bits=0,
        .clock_speed_hz=1000000,
        .duty_cycle_pos=128,        //50% duty cycle
        .mode=0,
        .spics_io_num=GPIO_CS_ADC,
        .cs_ena_posttrans=3,        //Keep the CS low 3 cycles after transaction, to stop slave from missing the last bit when CS has less propagation delay than CLK
        .queue_size=3
    };

    // SPI config for DAC
    spi_device_interface_config_t dacdevcfg={
        .command_bits=0,
        .address_bits=0,
        .dummy_bits=0,
        .clock_speed_hz=1000000,    //1MHz to keep within the specs of the MCP3008
        .duty_cycle_pos=128,        //50% duty cycle
        .mode=0,
        .spics_io_num=GPIO_CS_DAC,
        .cs_ena_posttrans=3,        //Keep the CS low 3 cycles after transaction, to stop slave from missing the last bit when CS has less propagation delay than CLK
        .queue_size=3
    };


 
    //Initialize the SPI bus and add device we want to send stuff to.
    ret=spi_bus_initialize(SENDER_HOST, &buscfg, DMA_CHAN);
    assert(ret==ESP_OK);
    ret=spi_bus_add_device(SENDER_HOST, &adcdevcfg, &adc_spi_handle);
    assert(ret==ESP_OK);
    ret=spi_bus_add_device(SENDER_HOST, &dacdevcfg, &dac_spi_handle);
    assert(ret==ESP_OK);

}

static uint16_t get_adc(uint8_t channel)
{
    esp_err_t ret;
    spi_transaction_t t;
    uint8_t sendbuf[3] = {0};
    uint8_t recvbuf[3] = {0};

    memset(&t, 0, sizeof(t));
    t.length=sizeof(sendbuf)*8;
    t.tx_buffer=sendbuf;
    t.rx_buffer=recvbuf;

    // We send three bytes. First one is for sync and start, then the configuration
    sendbuf[0] = 0x01;
    //           S/D    D2     D1     D0
    sendbuf[1] = 1<<7 | (channel&0x7)<<4;
    sendbuf[2] = 0x00; // do not care

    do
    {
        ret = spi_device_polling_transmit(adc_spi_handle, &t);
    } while (ret != ESP_OK);

    return ((recvbuf[1] & 0x07) << 8) + recvbuf[2];
}

static void set_dac(uint8_t channel, uint16_t value)
{
    esp_err_t ret;
    spi_transaction_t t;
    uint8_t sendbuf[2] = {0};
    uint8_t recvbuf[2] = {0};

    memset(&t, 0, sizeof(t));
    t.length=sizeof(sendbuf)*8;
    t.tx_buffer=sendbuf;
    t.rx_buffer=recvbuf;

	// We send sixteen bits. First four are config, last 12 are data
	//           A'/B   BUF    GA'    SHDN'  D11    D10    D9     D8 
	sendbuf[0] = ((channel & 0x01)<<7) | 0<<6 | 1<<5 | 1<<4 | ((value >> 8) & 0x0f);
	//           D7     D6     D5     D4     D3     D2     D1     D0
	sendbuf[1] = value & 0xff;

    do
    {
        ret = spi_device_polling_transmit(dac_spi_handle, &t);
    } while (ret != ESP_OK);
}

static uint16_t clamp_u16(float value, uint16_t min, uint16_t max)
{
    if (value < (float)min) {
        return min;
    }
    if (value > (float)max) {
        return max;
    }
    return (uint16_t)(value + 0.5f);
}

static float compute_secondary_channel(float primary)
{
    return primary * kApp2Scale + kApp2Offset;
}

static void write_throttle_outputs(float primary, float secondary)
{
    uint16_t primary_code = clamp_u16(primary, kDacMin, kDacMax);
    uint16_t secondary_code = clamp_u16(secondary, kDacMin, kDacMax);
    set_dac(0, primary_code << 2);
    set_dac(1, secondary_code << 2);
}

static void drive_throttle_from_pedal(float primary)
{
    float secondary = compute_secondary_channel(primary);
    output = primary;
    write_throttle_outputs(primary, secondary);
}

static void apply_pid_output(void)
{
    float secondary = compute_secondary_channel(output);
    write_throttle_outputs(output, secondary);
}


/**
 * @brief When interrupt occurs, we receive the counter value and display the time between two rising edge
 */
static void disp_captured_signal(void *arg)
{
    uint16_t value;
    uint32_t previous_cap_value = 0;

    capture evt;
    while (1) {
        xQueueReceive(cap_queue, &evt, portMAX_DELAY);
        gpio_set_level(GPIO_TIMING, 1);
        if (evt.sel_cap_signal == MCPWM_SELECT_CAP2) {
            current_cap_value = evt.capture_signal -  previous_cap_value;
            previous_cap_value = evt.capture_signal;
            current_cap_value = (current_cap_value / 10000) * (10000000000 / rtc_clk_apb_freq_get());
            //printf("CAP2 : %d us\n", current_cap_value);


        }
        gpio_set_level(GPIO_TIMING, 0);
    }
}

static void read_stick_buttons(void *arg)
{
    uint16_t adc_measurement=0;
    uint8_t lastButton = 0;
    uint16_t APP1_in, APP2_in;

    while(1)
    {
        adc_measurement = get_adc(0);
        APP1_in = get_adc(2);
        APP2_in = get_adc(3);
        float app1_value = (float)APP1_in;

        if (!cruise_control_state) {
            // cruise controller is turned off, make sure it is set to manual and mirror the pedal
            pid_manual(pid);
            drive_throttle_from_pedal(app1_value);
        } else {
            // we only need to run control logic if the cruise controller is turned on.
            volatile uint32_t current_cap_value_copy = current_cap_value;
            // Read process feedback, this is speed in Hz
            input = 1 / ((float)current_cap_value_copy / 1000000);

            if (!pid->automode) {
                // Cruise switch is on but PID is not taking over yet; mirror the pedal.
                drive_throttle_from_pedal(app1_value);
            }

            if (adc_measurement > 900)
            {
                // nothing
                lastButton = 0;
                // Check if need to compute PID
                if (pid_need_compute(pid))
                {

                    // Compute new PID output value
                    pid_compute(pid);
                    //Change actuator value
                    apply_pid_output();
                    //printf("tick %d\n", xTaskGetTickCount() / portTICK_RATE_MS);
                }
            }
            else if (adc_measurement > 600)
            {
                // CANCEL
                pid_manual(pid);
                drive_throttle_from_pedal(app1_value);
                lastButton = 1;
            }
            else if (adc_measurement > 431)
            {
                //SET/COAST
                if (lastButton != 2)
                {
                    if (!pid->automode)
                    {
                        // PID is not running, start it and set point
                        setpoint = input;
                        drive_throttle_from_pedal(app1_value);
                        printf("a %d %d o %.2f %.2f\n", APP1_in, APP2_in, output, compute_secondary_channel(output));
                        pid_auto(pid);
                    }
                    else
                    {
                        // decrement set point???
                        setpoint -= 1;
                    }
                }
                lastButton = 2;
            }
            else
            {
                // RESUME/ACCEL
                if (lastButton != 3) {
                    if (setpoint != 0) {
                        if (!pid->automode) {
                            // just resume to old setpoint
                            drive_throttle_from_pedal(app1_value);
                            printf("a %d %d o %.2f %.2f\n", APP1_in, APP2_in, output, compute_secondary_channel(output));
                            pid_auto(pid);
                        }
                        else
                        {
                            // go faster
                            setpoint += 1;
                        }
                    }
                }
                lastButton = 3;
            }
        }
        printf("in %.2f out %.2f setp %.2f v %d cstate %d pid %d\n", input, output, *pid->setpoint, adc_measurement, cruise_control_state, pid->automode);
        vTaskDelay(100 / portTICK_PERIOD_MS);
    }
}

void gpio_init()
{
    gpio_config_t io_conf;
    //disable interrupt
    io_conf.intr_type = GPIO_PIN_INTR_DISABLE;
    //set as output mode
    io_conf.mode = GPIO_MODE_OUTPUT;
    //bit mask of the pins that you want to set,e.g.GPIO18/19
    io_conf.pin_bit_mask = 1<<GPIO_TIMING | 1<<GPIO_DASHLIGHT | 1<<GPIO_RELAY;
    //disable pull-down mode
    io_conf.pull_down_en = 0;
    //disable pull-up mode
    io_conf.pull_up_en = 0;
    //configure GPIO with the given settings
    gpio_config(&io_conf);

    // init at 0
    gpio_set_level(GPIO_TIMING, 0);
    gpio_set_level(GPIO_DASHLIGHT, 0);
    gpio_set_level(GPIO_RELAY, 0);

    //interrupt of rising edge
    io_conf.intr_type = GPIO_PIN_INTR_POSEDGE;
    //bit mask of the pins, use GPIO4/5 here
    io_conf.pin_bit_mask = GPIO_INPUT_PIN_SEL;
    //set as input mode
    io_conf.mode = GPIO_MODE_INPUT;
    //enable pull-up mode
    io_conf.pull_up_en = 1;
    gpio_config(&io_conf);

    //install gpio isr service
    gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT);
    //hook isr handler for specific gpio pin
    gpio_isr_handler_add(GPIO_INPUT_STICK_POWER, gpio_isr_handler, (void*) GPIO_INPUT_STICK_POWER);
}

void app_main(void)
{

	// Prepare PID controller for operation
	pid = pid_create(&ctrldata, &input, &output, &setpoint, kp, ki, kd);
	// Set controler output limits, 12-bit 0-5V
	pid_limits(pid, 205, 871);

    spi_config();
    gpio_init();
    
    printf("Testing ...\n");

    cap_queue = xQueueCreate(1, sizeof(capture)); //comment if you don't want to use capture module
    mcpwm_example_config();
    xTaskCreate(disp_captured_signal, "mcpwm_config", 4096, NULL, 5, NULL);  //comment if you don't want to use capture module
    xTaskCreate(read_stick_buttons, "read_stick_buttons", 4096, NULL, 5, NULL); 
    
    //Never reached.
    //ret=spi_bus_remove_device(adc_spi_handle);
    //assert(ret==ESP_OK);
}
