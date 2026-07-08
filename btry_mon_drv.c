#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "platform_api_common.h"
#include "platform_headers.h"
#include "driver/adc.h"
#include "esp_adc_cal.h"
#include "btry_mon_drv.h"
#include "event_list.h"
#include "custom_os_queue.h"
#include "chrg_sts_drv.h"
#include "dimmer_drv.h"
#include "string.h"
#include "nvm_common.h"
#include "i2c_buf.h"
static const char *TAG = "BDRV";
static esp_adc_cal_characteristics_t adc1_chars;
extern void*low_btry_led_tmr;
uint8_t low_vt_btry_cnt;
uint8_t high_vt_btry_cnt;
uint8_t norm_vt_btry_cnt;
int  milli_v[30];
static uint8_t milli_count=0;
uint16_t prev_value = 0;
uint8_t avg_readiness = 0;

void (*chrg_func[2])(chrg_evnt status) = {chrg_wrking_state,chrg_err_state};
btry_state chrg_cur_st = WORKING_STATE;
chrg_evnt charg_event; 
void btry_init(void)
{

    ESP_LOGI(TAG,"btry_init");
   // esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_DEFAULT, 0, &adc1_chars);
   // ESP_ERROR_CHECK(adc1_config_width(ADC_WIDTH_BIT_DEFAULT));
   // ESP_ERROR_CHECK(adc1_config_channel_atten(ADC1_CHANNEL_3, ADC_ATTEN_DB_11));
    //btry_drv_cb.btry_volt_state =  NO_BTRY_VOLT_DTD;
#if 1
    npm1300_set_vbuslim(0x01); // Set VBUS input limit
    npm1300_set_vbus_ilim_crnt( _800MA); // Set VBUS input current limit
    //npm1300_set_vbus_ilim_startup(_500MA); // Set VBUS input current limit at startup
    npm1300_set_termination_voltage(_4V20); // Set termination voltage
    npm1300_set_termination_voltage_warm(_4V20);
    npm1300_chrg_crnt_lim(800);
    npm1300_vtrickel_config(vtrick_2V9);
    npm1300_iterm_config(sel0);
    npm1300_charger_disable_rechaarge_set();
    npm1300_charger_error_clrrl(STOP);
    npm1300_charger_error_clrrl(RESUME);
    temp_config();
    npm1300_enable_charger(1);
    npm1300_auto_time_update(1);
#endif
    //npm1300_read_vbat_adc_config(0,SINGLEMODE);
    //npm1300_pof_config(1, 0, POF2V9); // Configure Power Failure Detection
    //npm1300_tmr_cnfg( WAKEUPTIMER,0);
    //npm1300_btry_discharge_config(LOW);
    //npm1300_gpio_cnfg(0,GPOIRQ,_1MA,1,0,0,1);
    //npm1300_led_drv_on_off(0,LEDDRV0);
    //npm1300_led_drv_on_off(0,LEDDRV1);
    //npm1300_led_drv_on_off(0,LEDDRV1);
   //npm1300_buck_enable_diable(0,BUCK1);
    //npm1300_buck_enable_diable(0,BUCK2);
    //npm1300_buck_enable_diable(0,BUCK1PWM);
    //npm1300_buck_enable_diable(0,BUCK2PWM);
    //npm1300_ldio_enable_disable(0,LDSW1);
    //npm1300_ldio_enable_disable(0,LDSW2);
    //npm1300_trigger_v_measure(vsys);
    //npm1300_trigger_v_measure(ibat);
    //npm1300_trigger_v_measure(vbat);
    //max17048_init();
}
        //queue_event_send(BATTERY_DRV,WORKING_STATE,NULL,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
void btry_volt_prdic_cb()
{
    chrg_cur_st =WORKING_STATE;
    chrg_func[chrg_cur_st](charg_event);
    float bat_vol = npm1300_read_vbat();
    //vTaskDelay(pdMS_TO_TICKS(1));
    printf(" battery voltage %f\n",bat_vol);
    //vTaskDelay(5000 / portTICK_PERIOD_MS);
}
#if 0
void  btry_drv_volt_prdic_tmr_cb()
{
#if 0
    if(prev_value == 0)
    {
        prev_value = ((esp_adc_cal_raw_to_voltage(adc1_get_raw(ADC1_CHANNEL_3), &adc1_chars))*2);
    }
    else
    {

        save_voltage();
    }
#endif

    //uint16_t  btry_milli_volt = ((esp_adc_cal_raw_to_voltage(adc1_get_raw(ADC1_CHANNEL_3), &adc1_chars))*2);
    uint16_t  btry_milli_volt = npm1300_read_vbat();
    // it gives output in millivolt ,the vbat pin gives maximum voltage of   2 volt we multiple by 2 to make it as 4 volt .Ubtry_milli_volt = 2800;
    //btry_milli_volt = 4200;
    ESP_LOGI(TAG,"btry_mil_vlt %d", btry_milli_volt );
    }
//#endif

    //uint16_t  btry_milli_volt = ((esp_adc_cal_raw_to_voltage(adc1_get_raw(ADC1_CHANNEL_3), &adc1_chars))*2);
    uint16_t  btry_milli_volt = npm1300_read_vbat();
    // it gives output in millivolt ,the vbat pin gives maximum voltage of   2 volt we multiple by 2 to make it as 4 volt .Ubtry_milli_volt = 2800;
    //btry_milli_volt = 4200;
    ESP_LOGI(TAG,"btry_mil_vlt %d", btry_milli_volt );
    int16_t prev_diff_volt = btry_drv_cb.btry_volt - btry_milli_volt; // we find difference , in oder to negotiate the similar changes in battery voltage

    if(prev_diff_volt < 0)
    {
        prev_diff_volt = -1 * prev_diff_volt;
    }

    btry_drv_cb.btry_volt=btry_milli_volt;
    save_voltage();

    if(prev_diff_volt < MIN_CHANGE_THRES_MILI_VOLT) // 11 to 20
    {
        //return; // the minimum value change was ignored using btry count hence this return commanded
    }
    if(avg_readiness == 1)
    {
        uint16_t battery_volt = prev_value;
        if(battery_volt < BTRY_NORM_VOLT_THRESH)
        {
            high_vt_btry_cnt=0;
            norm_vt_btry_cnt=0;
            low_vt_btry_cnt++;
//#if 0
            if(low_vt_btry_cnt == LOW_VOLT_CNT_THRESH)
            {
                ESP_LOGW(TAG,"LOW BTRY VOLT DETECTED");
                low_btry_led_on_tmr_start();
                btry_drv_cb.btry_volt_state = NORM_TO_LOW_BTRY_VOLT_DTD;
                queue_event_send(BATTERY_DRV,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                low_vt_btry_cnt=0;
                //if it matches the high voltage threshold count it will change the battery state to normal to low battery volt and the thread will be passed
                //and the second time it checks whether the state is not a normal to low voltage and then only the consecutive count will be increased
            }
//#endif
            if(low_vt_btry_cnt == LOW_VOLT_CNT_THRESH)
            {
                if((battery_volt <= Functional_low_btry) && (battery_volt > Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != NORM_TO_FUNC_LOW_BTRY_DTD))
                {
                    btry_drv_cb.btry_volt_state = NORM_TO_FUNC_LOW_BTRY_DTD;
                    queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue); 
                }
                else if((battery_volt <= Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != FUNC_TO_NON_FUNC_LOW_BTRY_DTD))
                {
                    btry_drv_cb.btry_volt_state = FUNC_TO_NON_FUNC_LOW_BTRY_DTD;
                    queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                low_vt_btry_cnt=0;
            }
        }





        else if (battery_volt > BTRY_FULL_VOLT_THRESH && btry_drv_cb.btry_volt_state != NORM_TO_HIGH_BTRY_VOLT_DTD)
        {
            high_vt_btry_cnt++;
            norm_vt_btry_cnt=0;
            low_vt_btry_cnt=0;
            if(high_vt_btry_cnt == HIGH_VOLT_CNT_THRESH)
            {
                ESP_LOGW(TAG,"HI BTRY VLT DTCTD");
                btry_drv_cb.btry_volt_state = NORM_TO_HIGH_BTRY_VOLT_DTD;
                //queue_event_send(BATTERY_DRV,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                high_vt_btry_cnt=0;
                //if it matches the high voltage threshold count it will change the battery state to normal to high battery volt and the thread will be passed
                //and the second time it checks whether the state is not a normal to high voltage and then only the consecutive count will be increased
            }


        }
        else if (battery_volt >= BTRY_NORM_VOLT_THRESH && battery_volt <= BTRY_FULL_VOLT_THRESH && btry_drv_cb.btry_volt_state!= NORM_BTRY_VOLT_DTD)
        {
            high_vt_btry_cnt=0;
            norm_vt_btry_cnt++;
            low_vt_btry_cnt=0;
            if(norm_vt_btry_cnt == NORNAL_VOLT_CNT_THRESH) //if it matches the normal volatge count it will be pass that it is normal voltage 
            {
                ESP_LOGW(TAG,"NRM BTRY VLT DTCTD");
                btry_drv_cb.btry_volt_state = NORM_BTRY_VOLT_DTD;
                //dimmer_green_led_on(FULL_BRIGHTNESS);
                norm_vt_btry_cnt=0;
                // queue_event_send(BATTERY_DRV,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
            }

        }
    }

}
#endif
void chrg_wrking_state(chrg_evnt status)
{

    //UBaseType_t hwm = uxTaskGetStackHighWaterMark(btry_tmr_hndle);
    //ESP_LOGI(TAG, "Tmr Svc HWM: %d bytes | Used: %d bytes",hwm, configTIMER_TASK_STACK_DEPTH - hwm);
    //if (hwm < 500)
    //    ESP_LOGE(TAG, "CRITICAL STACK WARNING!");
    switch (status)
    {
        case CHARGE_DETECT:
            {
#if 1
                uint8_t vbus = npm1300_vbusin_status();
                uint8_t usb_det=npm1300_usbdetect_status();
                if ((vbus >> VBUSINPRESENT) & 0x01|| usb_det != 0x00) {
                    ESP_LOGI(TAG, "VBUSprsnt");
                    //npm1300_enable_charger(1);
#endif
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_ENABLED;
                    //chrg_func[chrg_cur_st](CHARGE_ENABLED);

                } else 
                {
                    ESP_LOGW(TAG, "VBUSntprsnt");
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_IDLE;
                    //chrg_func[chrg_cur_st](CHARGE_IDLE);  
                }
                break;
            }

        case CHARGE_ENABLED:
            {
                ESP_LOGI(TAG, "Charger enabled, detecting...");
                //npm1300_suspend_enable_disable(0);
                //npm1300_main_event_intrpt_set_clear(0,evnt_vbusin0,EVENTVBUSREMOVED);
                //npm1300_main_event_intrpt_set_clear(1,intrpt_vbusin0,EVENTVBUSREMOVED);
                //npm1300_main_event_intrpt_set_clear(1,evnt_vbusin0,EVENTVBUSDETECTED);
                //npm1300_main_event_intrpt_set_clear(1,intrpt_vbusin0,EVENTVBUSDETECTED);
                //npm1300_main_event_intrpt_set_clear(1,intrpt_gpio,  EVENTGPIOEDGEDETECT0);
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_STATUS;
                //chrg_func[chrg_cur_st](CHARGE_STATUS);
                break;
            }

        case CHARGE_STATUS:
            {
                float vsys = npm1300_read_vsys();
                float  btry_milli_volt = npm1300_read_vbat();
                ESP_LOGI(TAG,"btry_mil_vlt %f", btry_milli_volt );
                btry_milli_volt*=1000;
                // it gives output in millivolt ,the vbat pin gives maximum voltage of   2 volt we multiple by 2 to make it as 4 volt .Ubtry_milli_volt = 2800;
                btry_milli_volt = 200;
                ESP_LOGI(TAG,"btry_mil_vlt %f", btry_milli_volt );
                int16_t prev_diff_volt = btry_drv_cb.btry_volt - btry_milli_volt; // we find difference , in oder to negotiate the similar changes in battery voltage
                printf(" prev_diff_volt ---> %d\n",prev_diff_volt);
                if(prev_diff_volt < 0)
                {
                    printf(" prev if --//\n");
                    prev_diff_volt = -1 * prev_diff_volt;
                    printf(" prev if end --//\n");
                }
                printf(" before assign\n");
                btry_drv_cb.btry_volt=btry_milli_volt;

                if (btry_milli_volt >= BTRY_NORM_VOLT_THRESH && btry_milli_volt<= BTRY_FULL_VOLT_THRESH)
                {
                    ESP_LOGW(TAG,"NRM BTRY VLT DTCTD");
                    btry_drv_cb.btry_volt_state = NORM_BTRY_VOLT_DTD;

                    queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                //save_voltage();
                if(btry_milli_volt < BTRY_NORM_VOLT_THRESH)
                {
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_LOW;
                    //chrg_func[chrg_cur_st](CHARGE_LOW); 

                }
#if 0 

                ESP_LOGI(TAG, "vsys=%f mV vbat=%f mV", vsys, btry_milli_volt);
                uint8_t vbus = npm1300_vbusin_status();
                if ((vbus >> VBUSINPRESENT) & 0x01) {
                    puts(" vbus main ");
                    uint8_t chrg = npm1300_ch_sts(BCHGCHARG);
                    if (chrg & (1<<BATTERYDETECTED))
                    {
                        puts(" vbus in stst if");
                        if (chrg & (1 << COMPLETED)) {
                            chrg_cur_st =WORKING_STATE;
                            charg_event=CHARGE_COMPLETED;
                            //chrg_func[chrg_cur_st](CHARGE_COMPLETED);
                        }else if (chrg & (1<<CONSTANTCURRENT))
                        {
                            ESP_LOGI(TAG, "cnst_chrg_crnt");
                        }else if(chrg &(1<<CONSTANTVOLTAGE))
                        {
                            ESP_LOGI(TAG, "cnst_chrg_vlt");
                        }else if (chrg &(1<<SUPPLEMENTACTIVE))
                        {
                            ESP_LOGI(TAG, "splmnt_md");
                        }
                    }else
                    {
                        puts("  vbusin sts else");
                        uint32_t error_det=0;
                        error_det|=1<<16;
                        queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                    }

                } else { 
                    puts(" =WORKING_STATE");
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_IDLE;
                    //chrg_func[chrg_cur_st](CHARGE_IDLE);
                }

                uint8_t chrg_err = npm1300_btry_sns_error(err);
                uint8_t chrg_sns =  npm1300_btry_sns_error(sns);
                printf("  chrg_err %d   chrg_sns %d\n",chrg_err,chrg_sns);
                uint8_t rst = npm1300_rst_cause();
                if (chrg_err != 0) {
                    puts(" =WORKING_STATE _1 ");
                    chrg_cur_st =ERROR_STATE;
                    charg_event=CHARGE_LOGIC_ERROR;
                    //chrg_func[chrg_cur_st](CHARGE_LOGIC_ERROR);
                }
                if (chrg_sns !=0)
                {
                    puts(" =WORKING_STATE_2");
                    chrg_cur_st =ERROR_STATE;
                    charg_event=CHARGE_SNS_ERROR;
                    //chrg_func[chrg_cur_st](CHARGE_SNS_ERROR);
                }
                if (rst!=0)
                {
                    puts(" =WORKING_STATE_3");
                    chrg_cur_st =ERROR_STATE;
                    charg_event=RST_CAUSE;
                    //chrg_func[chrg_cur_st](RST_CAUSE);
                }
                if (vbus!=0x01 && vbus !=0x00)
                {
                    puts(" =WORKING_STATE_4");
                    chrg_cur_st =ERROR_STATE;
                    charg_event=VBUS_ERROR;
                    //chrg_func[chrg_cur_st](VBUS_ERROR);
                }
#endif
                puts(" charger status case en ");
                break;
            }

        case CHARGE_COMPLETED:
            {
                ESP_LOGI(TAG, "Charging completed");
                uint8_t vbus = npm1300_vbusin_status();
                uint8_t usb_det=npm1300_usbdetect_status();
                btry_drv_cb.btry_volt_state = NORM_TO_HIGH_BTRY_VOLT_DTD;
                queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                if (((vbus >> VBUSINPRESENT) & 0x01)!=1 || usb_det == 0x00) {
                    ESP_LOGI(TAG, "VBUSntprsnt");
                    npm1300_enable_charger(1);
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_DISABLED;
                    //chrg_func[chrg_cur_st](CHARGE_DISABLED);
                }
                else{
                    chrg_cur_st =WORKING_STATE;
                    charg_event=CHARGE_DETECT;
                    //chrg_func[chrg_cur_st](CHARGE_DETECT);
                }
                break;
            }


        case CHARGE_IDLE:
            {
                ESP_LOGI(TAG, "Charger idle");
                //npm1300_suspend_enable_disable(1);
                //npm1300_tmr_set(5,0.016);
                //npm1300_tmr_enable_disable(1);
                //npm1300_hibernation_enable_disable(1);
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_STATUS;
                //chrg_func[chrg_cur_st](CHARGE_STATUS);
                break;
            }

        case CHARGE_DISABLED:
            {
                ESP_LOGI(TAG, "Charger disabled");
                npm1300_enable_charger(0);
                npm1300_main_event_intrpt_set_clear(0,evnt_vbusin0,EVENTVBUSDETECTED);
                npm1300_main_event_intrpt_set_clear(0,intrpt_vbusin0,EVENTVBUSDETECTED);
                npm1300_main_event_intrpt_set_clear(1,evnt_vbusin0,EVENTVBUSREMOVED);
                npm1300_main_event_intrpt_set_clear(0,evnt_bcharger1,EVENTCHGCOMPLETED);
                npm1300_main_event_intrpt_set_clear(0,intrpt_gpio, EVENTGPIOEDGEDETECT0);
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_IDLE;
                //chrg_func[chrg_cur_st](CHARGE_IDLE);  
                break;
            }
        case CHARGE_LOW:
            {
                high_vt_btry_cnt=0;
                norm_vt_btry_cnt=0;
                low_vt_btry_cnt++;
                uint16_t  battery_volt = npm1300_read_vbat();
                if(low_vt_btry_cnt == LOW_VOLT_CNT_THRESH)
                {
                    if((battery_volt <= Functional_low_btry) && (battery_volt > Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != NORM_TO_FUNC_LOW_BTRY_DTD))
                    {
                        btry_drv_cb.btry_volt_state = NORM_TO_FUNC_LOW_BTRY_DTD;
                        queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue); 
                    }
                    else if((battery_volt <= Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != FUNC_TO_NON_FUNC_LOW_BTRY_DTD))
                    {
                        btry_drv_cb.btry_volt_state = FUNC_TO_NON_FUNC_LOW_BTRY_DTD;
                        queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                    }
                    low_vt_btry_cnt=0;
                }
                break;
            }
        case CHARGE_LOGIC_ERROR:
        case CHARGE_SNS_ERROR:
        case RST_CAUSE:
        case VBUS_ERROR:
            break;
    }
}
void chrg_err_state(chrg_evnt status)
{
    switch(status)
    {

        case CHARGE_LOGIC_ERROR:
            {

                uint8_t res = npm1300_chrg_err_rs();
                if(res &(1<<VBATLOW))
                {
                    ESP_LOGE(TAG, "battery low");
                }
                else if(res & (1<<TRICKLETIMEOUT))
                {
                    ESP_LOGE(TAG, "trck_tm_ot");
                    uint32_t error_det=0;
                    error_det|=1<<17;
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else if (res & (1<<MEASTIMEOUT))
                {
                    ESP_LOGE(TAG, "msrng_tm_ot");
                    uint32_t error_det=0;
                    error_det|=1<<22;
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

                }
                else if(res & (1<<CHARGETIMEOUT))
                {
                    ESP_LOGE(TAG, "chrg_tm_ot");
                    uint32_t error_det=0;
                    error_det|=1<<18;
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

                }
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_DETECT;
                //chrg_func[chrg_cur_st](CHARGE_DETECT);
                break;
            }
        case CHARGE_SNS_ERROR:
            {
                uint8_t sns = npm1300_chrg_sns_rs();
                if(sns &(1<<SENSORVBATLOW))
                {
                    ESP_LOGE(TAG, "battery low");
                }
                else if(sns & (1<<SENSORVTRICKLE))
                {
                    ESP_LOGE(TAG, "trickle voltage error");

                }
                else if (sns & (1<<SENSORRECHARGE))
                {
                    ESP_LOGE(TAG, "recharge required");

                }
                else if(sns & (1<<SENSORVTERM))
                {
                    ESP_LOGE(TAG, "reached term volt ");

                }
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_DETECT;
                //chrg_func[chrg_cur_st](CHARGE_DETECT);
                break;
            }
        case RST_CAUSE:
            {
                uint8_t rst =  npm1300_rst_cause();
                if(rst &(1<<SHIPMODEEXIT))
                {
                    ESP_LOGE(TAG, "shipmode");
                }
                else if(rst & (1<<BOOTMONITORTIMEOUT))
                {
                    ESP_LOGE(TAG, "bootmntrtmot");
                }
                else if (rst & (1<<WATCHDOGTIMEOUT))
                {
                    ESP_LOGE(TAG, "wdt");

                }
                else if(rst & (1<<LONGPRESSTIMEOUT))
                {
                    ESP_LOGE(TAG, "lngprs ");

                }else if(rst & (1<<THERMALSHUTDOWN))
                {
                    ESP_LOGE(TAG, "thrmlsht ");

                }else if(rst & (1<<VSYSLOW))
                {
                    ESP_LOGE(TAG, "vsylw ");

                }else if(rst & (1<<SWRESET))
                {
                    ESP_LOGE(TAG, "swrst");

                }
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_DETECT;
                //chrg_func[chrg_cur_st](CHARGE_DETECT);
                break;
            }
        case VBUS_ERROR:
            {
                uint8_t vbus = npm1300_vbusin_status();
                if(vbus &(1<<VBUSINCURRLIMACTIVE))
                {
                    ESP_LOGE(TAG, "High current than configured");
                    uint32_t error_det=0;
                    error_det|=1<<19;  
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else if(vbus & (1<<VBUSINOVRPROTACTIVE))
                {
                    ESP_LOGE(TAG, "over voltage");
                    uint32_t error_det=0;
                    error_det|=1<<20;
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                }
                else if (vbus & (1<<VBUSINUNDERVOLTAGE))
                {
                    ESP_LOGE(TAG, "under voltage");
                    uint32_t error_det=0;
                    error_det|=1<<21;
                    queue_event_send(CTRLR_THREAD,CHARGER_ERROR,(void*)error_det,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);

                }
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_DETECT;
                //chrg_func[chrg_cur_st](CHARGE_DETECT);
                break;
            }
        case CHARGE_LOW:
            {
                printf(" charge low\n");
                high_vt_btry_cnt=0;
                norm_vt_btry_cnt=0;
                low_vt_btry_cnt++;
                uint16_t  battery_volt = npm1300_read_vbat();
                if(low_vt_btry_cnt == LOW_VOLT_CNT_THRESH)
                {
                printf(" charge low_1\n");
                    if((battery_volt <= Functional_low_btry) && (battery_volt > Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != NORM_TO_FUNC_LOW_BTRY_DTD))
                    {
                        btry_drv_cb.btry_volt_state = NORM_TO_FUNC_LOW_BTRY_DTD;
                        queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue); 
                    }
                    else if((battery_volt <= Non_functional_low_btry) && (btry_drv_cb.btry_volt_state != FUNC_TO_NON_FUNC_LOW_BTRY_DTD))
                    {
                        btry_drv_cb.btry_volt_state = FUNC_TO_NON_FUNC_LOW_BTRY_DTD;
                        queue_event_send(CTRLR_THREAD,btry_drv_cb.btry_volt_state,(void*)btry_drv_cb.btry_volt,0,IPC_THREAD_CONTEXT,PLD_NOT_PRESENT,IPC_PLD_FREE_NOT_REQ,controller_queue);
                    }
                    low_vt_btry_cnt=0;
                }
                chrg_cur_st =WORKING_STATE;
                charg_event=CHARGE_DETECT;
                //chrg_func[chrg_cur_st](CHARGE_DETECT);
                break;
            }
        case CHARGE_ENABLED:
        case CHARGE_DISABLED:
        case CHARGE_DETECT: 
        case CHARGE_IDLE:  
        case CHARGE_STATUS:
        case CHARGE_COMPLETED:
            break;
    }


}

//percentage calculation 
//without and with charger connected.

uint8_t get_btry_lvl(void)
{
    int8_t btry_percent=INVALID_PERCENTAGE;

#ifndef HARDWARE_SIM
    //uint8_t  btry_percent = (prev_value-WITH_CHARGE_BTRY_LOW_VOLT_THRESH)/(float)(WITH_CHARGE_BTRY_HIGH_VOLT_THRESH-WITH_CHARGE_BTRY_LOW_VOLT_THRESH)*100;
    if((get_chrge_value()==CHARGE_PIN_NOT_CONNECTED) && (avg_readiness)) //if charge not connected then only we can able to calculate the exact btry per
    {
        btry_percent =((btry_drv_cb.btry_volt-BTRY_PERCENT_ZERO)/(float)(BTRY_FULL_VOLT_THRESH-BTRY_PERCENT_ZERO))*100;
        if(btry_percent > 100)
        {
            btry_percent=100;
        }
        if(btry_percent<0)
        {
            btry_percent=0;
        }
    }

    return btry_percent;
#else
    uint8_t  btry_percent = 40;
    ESP_LOGW(TAG,"btry_prcnt %d",btry_percent);
    return btry_percent;
#endif
}

uint8_t soc_of_btry()
{
  float soc=0;
  max17048_read_soc(&soc);
  return soc;
}
int save_voltage()
{
    milli_v[milli_count] = btry_drv_cb.btry_volt;
    milli_count++;
    int curnt_btry_val=0;
    if(milli_count == 20)
    {
        avg_readiness=1;
        milli_count = 0;
        curnt_btry_val = battery_mV_avg(milli_v);
        if(prev_value!=0)
        {
            int diff = (curnt_btry_val - prev_value);
            if(diff < 0)
            {
                diff = -1 * diff;
            }

            if(diff > 35)
            {
                prev_value = curnt_btry_val;
            }
        }
        else
        {
            prev_value=curnt_btry_val;
        }
    }
    return prev_value;
}
int battery_mV_avg(int* milli_v)
{
    int sum = 0;
    for (int i = 0; i < 10; i++) {
        sum += milli_v[i];
    }
    return (int) sum/10;
}




void reset_battery_param()
{
    prev_value=0;
    avg_readiness=0;
    memset(milli_v, 0, sizeof(milli_v));
    milli_count=0;
    ESP_LOGW(TAG,"rst_btry_param");
}

esp_err_t npm1300_set_vbuslim(uint8_t code)
{
    return i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(VBUSIN_BASE_ADDR, TASKUPDATEILIMSW), 2,&code,1);
}
esp_err_t npm1300_set_vbus_ilim_crnt(enum vbuscrnt crnt)
{
    uint8_t val =(uint8_t) crnt;
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(VBUSIN_BASE_ADDR,VBUSINILIM0), 2,&val,1);
}

esp_err_t npm1300_set_vbus_ilim_startup(uint8_t code)
{
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(VBUSIN_BASE_ADDR,VBUSINILIMSTARTUP), 2,&code,1);
}
void npm1300_suspend_enable_disable(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(VBUSIN_BASE_ADDR, VBUSSUSPEND),2, &val,1);
}
uint8_t npm1300_usbdetect_status()
{
    uint8_t val;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(VBUSIN_BASE_ADDR, USBCDETECTSTATUS),2,&val,1);
    return val;
}
uint8_t npm1300_vbusin_status()
{
    uint8_t sts;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(VBUSIN_BASE_ADDR, VBUSINSTATUS),2,&sts,1);
    return sts;
}
//Charger Functions
void npm1300_charger_error_clrrl(enum diethrs_stp_res error_code)
{
    uint8_t val =1;
    switch(error_code) {
        case CLEAR:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, TASKCLEARCHGERR),2, &val,1);
            break;
        case RELEASE:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, TASKRELEASEERR), 2,&val,1);
            break;

    }    
}
void npm1300_clear_safety_timer()
{
    uint8_t val =1;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR,  TASKCLEARSAFETYTIMER),2,&val , 1);
} 
void npm1300_chrg_crnt_lim(uint16_t Ichg)
{
    uint8_t msb_val= floor(Ichg/4);
    uint8_t lsb_val = (Ichg % 2 == 0) ? 0 : 1;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETMSB), 2,&msb_val,1);
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETLSB),2, &lsb_val,1);      
}
void npm1300_btry_discharge_config(enum disch val)
{
    switch(val) {
        case LOW:
            {
                uint8_t msb=42;
                uint8_t lsb =0;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGEMSB),2, &msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGELSB), 2,&lsb,1);        
            }
            break;
        case HIGH:     
            {
                uint8_t msb=207;
                uint8_t lsb =1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGEMSB),2,  &msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGELSB), 2, &lsb,1);        
            }
            break;
    }   
}
uint16_t npmc1300_chrg_crnt_read()
{
    uint8_t msb ,lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETMSB),2,&msb,1);
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETLSB),2,&lsb,1);
    uint16_t val= ((msb << 1) | lsb)*1.25; 
    return val;
}
uint16_t npm1300_btry_discharge_crnt()
{
    uint8_t msb ,lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGEMSB),2,&msb,1);
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGISETDISCHARGELSB),2,&lsb,1);
    uint16_t val= ((msb << 1) | lsb)*0.836; 
    return val;
}
void npm1300_btry_disable_charge_warm()
{
    uint8_t val =1;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGCONFIG), 2,&val,1);
}
esp_err_t npm1300_set_termination_voltage(enum vterm V)
{
    uint8_t val =(uint8_t ) V;
    printf(" terminating volt set = %d\n",val);
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR ,BCHGVTERM), 2,&val,1);
}
esp_err_t npm1300_set_termination_voltage_warm(enum vterm V)
{
    uint8_t val =(uint8_t ) V;
    printf(" terminating volt set = %d\n",val);
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR ,BCHGVTERMR), 2,&val,1);
}
uint8_t npm1300_iterm_config(enum iterm iterm)
{
    uint8_t itrm=(uint8_t)iterm;
    return i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGITERMSEL),2, &itrm,1);
}
uint8_t npm1300_vtrickel_config(enum Vtrickle vtrickle)
{
    uint8_t vt =(uint8_t)vtrickle;
    return i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGVTRICKLESEL),2, &vt,1);
}
void npm1300_charger_disable_rechaarge_set()
{
    uint8_t temp=0x03;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGDISABLESET),2, &temp,1);
}
void npm1300_ntc_btr_thrsh( enum ntc_sts ntc,double ntc_rb,double B,uint8_t temp,uint8_t ntc_temp)
{
    double Ktemp = (temp + 273.15);
    double Kntc_temp = (ntc_temp + 273.15);
    double rt = ntc_rb* exp(B * (1.0 / Ktemp - 1.0 / Kntc_temp));
    uint16_t Kntc = round(1024*(rt/(rt+ntc_rb)));
    uint8_t msb = (Kntc >> 2) & 0xFF;
    uint8_t lsb = Kntc & 0x03;
    switch(ntc){
        case COLD:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCCOLD), 2,&msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCCOLDLSB), 2,&lsb,1);
            }
            break;
        case WARM:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR,  NTCWARM),2, &msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR,  NTCWARMLSB),2,&lsb,1);
            }
            break;
        case COOL:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCCOOL),2,&msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCCOOLLSB),2,&lsb,1);
            }
            break;  
        case HOT:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCHOT), 2,&msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCHOTLSB),2, &lsb,1);
            }
            break;
    }
}
void temp_config()
{
    uint8_t temp=0x64;
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPSTOP), 2, &temp, 1);

// Write DIETEMPRESUME register
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPRESUME),2, &temp, 1);
}
void npm1300_die_temp_thrsh(enum diethrs_stp_res stop,uint8_t temp)
{
    uint16_t Kdietemp = round((394.67-temp)/0.7926);
    uint8_t msb = (Kdietemp >> 2) & 0xFF;
    uint8_t lsb = Kdietemp & 0x03;
    switch(stop){
        case STOP:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPSTOP),2, &msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPSTOPLSB), 2,&lsb,1);
            }
            break;
        case RESUME:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPRESUME),2, &msb,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPRESUMELSB),2,&lsb,1);
            }
            break;
    }
}
uint8_t npm1300_ch_sts(enum chrg_sts sts)
{
    uint8_t st=0;
    switch(sts) {
        case BCHGILIM:
            i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGILIMSTATUS),2,&st,1);
            break;
        case NTCSTS:
            i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, NTCSTATUS),2,&st,1);
            break;
        case DIESTS:
            i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, DIETEMPSTATUS),2,&st,1);
            break;
        case BCHGCHARG:
            i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGCHARGESTATUS),2,&st,1);
            break;

    }
    return st;
}
uint8_t npm1300_btry_sns_error(enum er_sns reason)
{
    switch(reason) {
        case err:
            {
                uint8_t val;
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGERRREASON),2,&val,1);
                return val;
                break;
            }
        case sns:
            {
                uint8_t val;
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BCHARGER_BASE_ADDR, BCHGERRSENSOR),2,&val,1);
                return val;
            }
        default:
            ESP_LOGE(TAG, "Invalid error reason requested: %d", reason);
            return 0;
    }
}
esp_err_t npm1300_enable_charger(bool enable)
{
    uint8_t val =0x01;
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR,(enable ? BCHGENABLESET: BCHGENABLECLR)),2,&val,1 );
}
esp_err_t npm1300_enable_charger_cool(bool enable)
{
    uint8_t val =0x02;
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(BCHARGER_BASE_ADDR,(enable ? BCHGENABLESET: BCHGENABLECLR)),2,&val,1);
}

//buck functions
void npm1300_buck_set_vout(enum buck_mode buck,enum volt vout)
{
    uint8_t vt =(uint8_t)vout;
    switch (buck)
    {
        case BUCK1NORM:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK1NORMVOUT),2, &vt,1);
            break;                                                                      
        case BUCK1RET:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK1RETVOUT),2, &vt,1);
            break;
        case BUCK2NORM:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK2NORMVOUT),2,&vt,1);
            break;
        case BUCK2RET:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK2RETVOUT),2,&vt,1);
            break;
    }
}
void npm1300_buck_enable_diable(bool enable,enum bucks buck)
{
    uint8_t val =1;
    switch(buck) {
        case BUCK1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR,(enable ? BUCK1ENASET: BUCK1ENACLR)),2,&val,1);
            break;
        case BUCK2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, (enable ?BUCK2ENASET:BUCK2ENACLR)),2,&val,1);
            break;
        case BUCK1PWM:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR,(enable ? BUCK1PWMSET:BUCK1PWMCLR)),2,&val,1);
            break;
        case BUCK2PWM:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR,(enable ? BUCK2PWMSET:BUCK2PWMCLR)),2,&val,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid buck selection: %d", buck);
    }
}
void npm1300_buck_ctrl(enum buck_ctrl ctrl,enum ldsw_buck_gpio gpio1,enum ldsw_buck_gpio gpio2,uint8_t bk1inv,uint8_t bk2inv)
{
    uint8_t buck_ctrl = 0;
    switch(ctrl)
    {
        case gpiot:
            {
                buck_ctrl= bk2inv<<7|bk1inv<<6|gpio2<<3|gpio1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKENCTRL), 2,&buck_ctrl,1);
            }
            break;
        case volt:
            {
                buck_ctrl = bk2inv<<7|bk1inv<<6|gpio2<<3|gpio1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKVRETCTRL),2, &buck_ctrl,1);
            }
            break;
        case pwm:
            {
                buck_ctrl = bk2inv<<7|bk1inv<<6|gpio2<<3|gpio1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKPWMCTRL), 2,&buck_ctrl,1);
            }
            break;
    }
}
void npm1300_buck_sw_ctrl(enum buck_sw_ctr ctrl,uint8_t enb)
{

    switch(ctrl) {
        case VSETANDSWCTRL:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKSWCTRLSEL), 2,&enb,1);
            break;
        case SWCTRL:
            {
                uint8_t enable =enb<<1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKSWCTRLSEL), 2,&enable,1);
            }
            break;
        default:
            ESP_LOGE(TAG, "Invalid buck switch control selection: %d", ctrl);
    }
}
uint8_t buckvoutsts(enum bucks buck)
{
    switch(buck) {
        case BUCK1:
            {
                uint8_t val =0;
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK1VOUTSTATUS),2,&val,1);
                return val;
                break;
            }
        case BUCK2:
            { 
                uint8_t val=0;
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCK2VOUTSTATUS),2,&val,1);
                return val;
                break;
            }
        default:
            ESP_LOGE(TAG, "Invalid buck status requested: %d", buck);
            return 0;
    }
}
void buckctrl0(enum bucks buck, uint8_t pfm, uint8_t pldwn)
{
    uint8_t buck_ctrl = 0;
    switch(buck) {
        case BUCK1:
            buck_ctrl = pldwn << 2 | pfm;
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKCTRL0), 2,&buck_ctrl,1);
            break;
        case BUCK2:
            buck_ctrl = pfm << 3| pfm<<1;
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKCTRL0), 2,&buck_ctrl,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid buck control selection: %d", buck);
    }
}
uint8_t npm1300_buck_status()
{
    uint8_t val =0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(BUCK_BASE_ADDR, BUCKSTATUS),2,&val,1);
    return val;
}
//ldsw functions
void npm1300_ldio_enable_disable(bool enable, enum ldsw ldio)
{
    uint8_t val =1;
    switch(ldio) {
        case LDSW1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, (enable ? TASKLDSW1SET : TASKLDSW1CLR)), 2,&val,1);
            break;
        case LDSW2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, (enable ? TASKLDSW2SET : TASKLDSW2CLR)), 2,&val,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid LDSW selection: %d", ldio);
    }
}
uint8_t npm1300_ldsw_status()
{
    uint8_t val=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSWSTATUS),2,&val,1);
    return val;
}
void npm1300_ldsw_gpio_config(enum ldsw ldio,enum ldsw_buck_gpio gpio,uint8_t inv)
{
    uint8_t ldsw= inv<<3|gpio;
    switch(ldio) {
        case LDSW1:
            {  
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW1GPISEL),2, &ldsw,1);
            }
            break;
        case LDSW2:
            {
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW2GPISEL),2, &ldsw,1);
            }
            break;
        default:
            ESP_LOGE(TAG, "Invalid LDSW GPIO selection: %d", ldio);
    }
}
void npm1300_ldsw_config(enum ldsw ldio, enum LDSW_LDO ldo,uint8_t disch,uint8_t sftstrtdsb)
{

    switch(ldio) {
        case LDSW1:
            {
                uint8_t config = disch<<6|ldo << 2 | sftstrtdsb;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSWCONFIG),2, &config,1);
            }
            break;
        case LDSW2:
            {
                uint8_t config = disch<<7|ldo << 4 | sftstrtdsb<<1;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSWCONFIG), 2,&config,1);
            }
            break;
        default:
            ESP_LOGE(TAG, "Invalid LDSW configuration selection: %d", ldio);
    }
}
void npm1300_ldsw_ldo_sel(enum ldsw ldio, uint8_t ldswo)
{

    switch(ldio) {
        case LDSW1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW1LDOSEL),2, &ldswo,1);
            break;
        case LDSW2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW2LDOSEL), 2,&ldswo,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid LDSW LDO selection: %d", ldio);
    }
}
void npm1300_ldsw_set_vout(enum ldsw ldio,enum volt vout)
{
    uint8_t vt = (uint8_t)vout;
    switch(ldio) {
        case LDSW1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW1VOUTSEL),2, &vt,1);
            break;
        case LDSW2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LDSW_BASE_ADDR, LDSW2VOUTSEL), 2,&vt,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid LDSW VOUT selection: %d", ldio);
    }
}
//led driver functions
void npm1300_led_drv_on_off(bool enable,enum led_drv led)
{
    uint8_t val=1;
    switch(led) {
        case LEDDRV0:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR, (enable ? LEDDRV0SET :  LEDDRV0CLR)),2,&val,1);
            break;
        case LEDDRV1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR, (enable ? LEDDRV1SET :  LEDDRV1CLR)),2,&val,1);
            break;
        case LEDDRV2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR, (enable ? LEDDRV2SET :  LEDDRV2CLR)), 2,&val,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid LED driver selection: %d", led);
    }
}
void npm1300_led_mode(enum led_drv led,enum ld_drv_mode mode)
{
    uint8_t val = (uint8_t)mode;
    switch(led) {
        case LEDDRV0:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR,  LEDDRV0MODESEL), 2,&val,1);
            break;
        case LEDDRV1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR,  LEDDRV0MODESEL),2, &val,1);
            break;
        case LEDDRV2:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(LEDDRV_BASE_ADDR,  LEDDRV0MODESEL),2, &val,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid LED driver mode selection: %d", led);
    }
}
// GPIO functions
void npm1300_gpio_cnfg(uint8_t gpio,enum gpio_mode md,enum gpio_drive drv,uint8_t pullen,uint8_t pulldis,uint8_t open_drain,uint8_t debounce)
{
    switch(gpio) {
        case 0:
            {
                uint8_t mode =(uint8_t)md;
                uint8_t drive =(uint8_t)drv;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_mode[0]),2, &mode,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_drive[0]), 2,&drive,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_puen[0]),2, &pullen,1); 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_pden[0]),2, &pulldis,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_od[0]), 2,&open_drain,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_debounce[0]),2, &debounce,1);
            }
            break;
        case 1:
            {
                uint8_t mode =(uint8_t)md;
                uint8_t drive =(uint8_t)drv;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_mode[1]), 2,&mode,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_drive[1]), 2,&drive,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_puen[1]),2, &pullen,1); 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_pden[1]),2, &pulldis,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_od[1]),2, &open_drain,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_debounce[1]),2, &debounce,1);
            }
            break;
        case 2:
            {
                uint8_t mode =(uint8_t)md;
                uint8_t drive =(uint8_t)drv;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_mode[2]), 2,&mode,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_drive[2]),2,& drive,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_puen[2]),2, &pullen,1); 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_pden[2]),2,&pulldis,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_od[2]),2,&open_drain,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_debounce[2]),2, &debounce,1);
            }
            break;
        case 3:
            {
                uint8_t mode =(uint8_t)md;
                uint8_t drive =(uint8_t)drv;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_mode[3]), 2,&mode,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_drive[3]), 2,&drive,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_puen[3]),2,& pullen,1); 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_pden[3]),2,& pulldis,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_od[3]),2,& open_drain,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_debounce[3]), 2,&debounce,1);
            }
            break;
        case 4:
            {
                uint8_t mode =(uint8_t)md;
                uint8_t drive =(uint8_t)drv;
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_mode[4]),2, &mode,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_drive[4]),2, &drive,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_puen[4]), 2,&pullen,1); 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_pden[4]), 2,&pulldis,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_od[4]), 2,&open_drain,1);
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, gpio_debounce[4]), 2,&debounce,1);
            }
            break;
        default:
            ESP_LOGE(TAG, "Invalid GPIO number: %d", gpio);

    } 

}
uint8_t npm1300_gpio_sts()
{
    uint8_t val=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(GPIOS_BASE_ADDR, GPIOSTATUS),2,&val,1);
    return val;
}
//adc functions
void npm1300_trigger_v_measure(enum measure msr)
{
    uint8_t val =1;
    switch(msr) {
        case vbus7:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKVBUS7MEASURE),2,&val, 1);
            break;
        case vsys:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKVSYSMEASURE),2,&val, 1);
            break;
        case ibat:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKIBATMEASURE),2,&val, 1);
            break;
        case vbat:
            printf(" vbat measure\n");
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKVBATMEASURE), 2,&val,1);
            break;
        case ntcadc:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKNTCMEASURE),2,&val, 1);
            break;
        case dietempadc:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKTEMPMEASURE),2,&val, 1);
            break;
        case delayvbat:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKDELAYEDVBATMEASURE), 2,&val,1);
            break;
        default:
            ESP_LOGE(TAG, "Invalid measurement type: %d", msr);
    }
}
uint8_t npm1300_read_vbat_adc_config(uint8_t enb,enum adc_config adc_config)
{
    uint8_t config =0;
    config= adc_config<<VBATBURSTENABLE|enb<<VBATAUTOENABLE;
    return i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCCONFIG),2, &config,1);
}
float npm1300_read_vbat()
{
#if 1
    npm1300_trigger_v_measure(0);
    uint8_t msb, lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVBATRESULTMSB),2,&msb,1);

    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP0RESULTLSBS),2,&lsb,1);

    float val = (msb << 2) | (lsb&VBATRESULTLSB);
    val = (val/1023.0f) * 5.0f;  // Convert to adc to voltage

    return val;
#endif

}
float npm1300_read_vsys()
{
    npm1300_trigger_v_measure(1);
    uint8_t msb, lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVSYSRESULTMSB),2,&msb,1);

    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP0RESULTLSBS),2,&lsb,1);

    float val = (msb << 2) | ((lsb>>VSYSRESULTLSB)&VBATRESULTLSB);
    val = (val / 1023.0f) * 6.375f;
    return val;
}
void npm1300_ntc_cntrl(enum ntc_config ntc_reg)
{
    uint8_t val =(uint8_t)ntc_reg;
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCNTCRSEL),2,&val,1);
}
void npm1300_adc_auto_measurent(enum ntc_die val,enum therm_msr ntc_cnf, enum die_msr die_cnf)
{
    uint8_t config = die_cnf<<2|ntc_cnf;
    switch(val) {
        case ntc1:
            i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCAUTOTIMCONF), 2,&config,1);
            break;
        case die:
            i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCAUTOTIMCONF), 2,&config,1);
            break;   
    }
}
uint16_t npm1300_read_ntc(double beta)
{
    uint8_t msb, lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCNTCRESULTMSB),2,&msb,1);
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP0RESULTLSBS),2,&lsb,1);
    uint16_t val = (msb << 2) | ((lsb>>NTCRESULTLSB)&VBATRESULTLSB);
    val =1.0 / ( (1.0 / 298.15) - (1.0 / beta) * log((1024.0 / val) - 1.0) ); 
    return val;
}
uint16_t npm1300_read_die_temp()
{
    uint8_t msb, lsb;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCTEMPRESULTMSB),2,&msb,1);
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP0RESULTLSBS),2,&lsb,1);
    uint16_t val = (msb << 2) | ((lsb>>TEMPRESULTLSB)&VBATRESULTLSB);
    val =  394.67-(val * 0.7926); // Convert to temperature in Celsius
    return val;
}
uint16_t npm1300_burst_vbat_read(enum burst_bats bat)
{
    uint8_t msb,lsb;
    uint16_t val = 0;
    switch(bat){
        case VBAT0:
            {
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVBAT0RESULTMSB),2,&msb,1);
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP1RESULTLSBS),2,&lsb,1);
                val = (msb << 2) | (lsb&VBAT0RESULTLSB);
                val = (val * 5)/1023;  // Convert to adc to voltag
            }
            break;
        case VBAT1:
            { 
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVBAT1RESULTMSB),2,&msb,1);
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP1RESULTLSBS),2,&lsb,1);
                val = (msb << 2) | ((lsb>>VBAT1RESULTLSB)&VBAT0RESULTLSB);
                val = (val * 5)/1023;  // Convert to adc to voltag
            }
            break;
        case VBAT2:
            {
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVBAT2RESULTMSB),2,&msb,1);
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP1RESULTLSBS),2,&lsb,1);
                val = (msb << 2) | ((lsb>>VBAT2RESULTLSB)&VBAT0RESULTLSB);
                val = (val * 5)/1023;  // Convert to adc to voltag
            }
            break;  
        case VBAT3:
            {
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCVBAT3RESULTMSB),2,&msb,1);
                i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR,ADCGP1RESULTLSBS),2,&lsb,1);
                val = (msb << 2) | ((lsb>>VBAT3RESULTLSB)&VBAT0RESULTLSB);
                val = (val * 5)/1023;  // Convert to adc to voltag
            }
            break;
    }
    return val;

}
void npm1300_auto_time_update(uint8_t time_enb)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, TASKAUTOTIMUPDATE), 2,&time_enb,1);
}
esp_err_t npm1300_delay_vbat_cnfg_time(uint8_t time)
{
    return i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCDELTIMCONF), 2,&time,1);
}
uint8_t npm1300_adc_ibat_ms_sts()
{
    uint8_t sts;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ADC_BASE_ADDR, ADCIBATMEASSTATUS),2,&sts,1);
    return sts;
}
//pof functions
void npm1300_pof_config(uint8_t enb1,uint8_t enb2,uint8_t thrsh)
{
    uint8_t pof=thrsh<<2|enb2<<1|enb1;
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(POF_BASE_ADDR ,POFCONFIG), 2,&pof,1);
}
//timer functions
void npm1300_tmr_set(uint8_t time ,float ftimer)
{
    uint8_t timerlo = time/ftimer;
    uint8_t timermid= (timerlo >> 8) & 0xFF;
    uint8_t timerhi = (timerlo >> 16) & 0xFF;
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(TIMER_BASE_ADDR,TIMERHIBYTE), 2,&timerhi,1);
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(TIMER_BASE_ADDR,TIMERMIDBYTE),2,&timermid,1);
    i2c_drv_write(NPM1300_I2C_ADDR,NPM1300_REG_ADDR(TIMER_BASE_ADDR,TIMERLOBYTE),2,&timerlo,1);
}
void npm1300_tmr_enable_disable(bool enable)
{
    uint8_t val =1;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(TIMER_BASE_ADDR, (enable ? TIMERSET : TIMERCLR)),2,&val,1);
}
void npm1300_tmr_strobe(uint8_t strobe)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(TIMER_BASE_ADDR, TIMERTARGETSTROBE), 2,&strobe,1);
    // 24 bit timer load val
}
void npm1300_wt_dkick(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(TIMER_BASE_ADDR, WATCHDOGKICK), 2,&val,1);
}
void npm1300_tmr_cnfg(enum timer_confg mode,uint8_t scl)
{
    uint8_t config = scl << 3 |mode;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(TIMER_BASE_ADDR, TIMERCONFIG), 2,&config,1);
}
uint8_t npm1300_tmr_sts()
{
    uint8_t tmr;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(TIMER_BASE_ADDR, TIMERSTATUS),2,&tmr,1);
    return tmr;
}
//ship and hibernation functions
void npm1300_ship_mode_enable_disable(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR,  TASKENTERSHIPMODE),2, &val,1);
}
void npm1300_hibernation_enable_disable(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR, TASKENTERHIBERNATE), 2,&val,1);
}
void npm1300_ship_strobe_cnfg(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR,  TASKSHPHLDCFGSTROBE),2,&val,1);
}
void npm1300_shp_rst_cnfg(uint8_t val)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR,  TASKRESETCFG),2,&val,1);
}
void npm1300_ship_cnfg(enum shp_prs_tmr tmr)
{
    uint8_t t =(uint8_t)tmr;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR,  SHPHLDCONFIG),2, &t,1);
}
uint8_t npm1300_ship_sts()
{
    uint8_t sts=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR, SHPHLDSTATUS),2,&sts,1);
    return sts;
}
void npm1300_lngprs_cnfg(uint8_t lngprs,uint8_t shphlbutton)
{
    uint8_t val = shphlbutton << 1 | lngprs;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(SHIP_BASE_ADDR,   LPRESETCONFIG),2, &val,1);
}
//main events
void npm1300_ful_reboot_rst(uint8_t set)
{
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (TASKSWRESET)),2, &set,1);
}
void npm1300_main_event_intrpt_set_clear(uint8_t set,enum event_st_clr event,uint8_t field)
{
    uint8_t main_event[TOTAL_EVENTS] = {0};

    switch (event)
    {
        case evnt_adc:
            {
                main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSADCSET :  EVENTSADCCLR)),2, &val,1);
            }
            break; 
        case intrpt_adc:
            {
                main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ?  INTENEVENTSADCSET :   INTENEVENTSADCCLR)), 2,&val,1);
            }
            break;
        case evnt_bcharger0:
            {
                main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSBCHARGER0SET :  EVENTSBCHARGER0CLR)),2, &val,1);
            }
            break;
        case intrpt_bcharger0:
            {
                main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSBCHARGER0SET :  INTENEVENTSBCHARGER0CLR)),2,&val,1);
            }
            break; 
        case evnt_bcharger1:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSBCHARGER1SET :  EVENTSBCHARGER1CLR)),2, &val,1);
            }
            break;
        case intrpt_bcharger1:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSBCHARGER1SET :  INTENEVENTSBCHARGER1CLR)),2, &val,1);
            }
            break;
        case evnt_bcharger2:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSBCHARGER2SET :  EVENTSBCHARGER2CLR)), 2,&val,1);
            }
            break;
        case intrpt_bcharger2:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSBCHARGER2SET :  INTENEVENTSBCHARGER2CLR)),2, &val,1);
            }
            break;
        case evnt_shphld:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSSHPHLDSET :  EVENTSSHPHLDCLR)),2, &val,1);     
            }
            break;
        case intrpt_shphld:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSSHPHLDSET :  INTENEVENTSSHPHLDCLR)),2, &val,1);
            }
            break;
        case evnt_vbusin0:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSVBUSIN0SET :  EVENTSVBUSIN0CLR)), 2,&val,1);
            }
            break;
        case intrpt_vbusin0:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSVBUSIN0SET :  INTENEVENTSVBUSIN0CLR)),2,&val,1);
            }
            break;
        case evnt_vbusin1:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSVBUSIN1SET :  EVENTSVBUSIN1CLR)), 2,&val,1);
            }
            break;
        case intrpt_vbusin1:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSVBUSIN1SET :  INTENEVENTSVBUSIN1CLR)),2, &val,1);
            }
            break;    
        case evnt_gpio:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event];
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? EVENTSGPIOSET :  EVENTSGPIOCLR)),2, &val,1);
            }
            break;    
        case intrpt_gpio:
            {          main_event[event]=field;
                uint8_t val =1<<main_event[event]; 
                i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(MAIN_BASE_ADDR, (set ? INTENEVENTSGPIOSET :  INTENEVENTSGPIOCLR)),2, &val,1);
            }
            break;

    }
}
uint8_t npm1300_main_event_intrpt_check(enum event_st_clr event, uint8_t field)
{
    uint16_t reg_addr = 0;

    switch (event)
    {
        case evnt_adc:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSADCSET);
            break;
        case intrpt_adc:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSADCSET);
            break;
        case evnt_bcharger0:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSBCHARGER0SET);
            break;
        case intrpt_bcharger0:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSBCHARGER0SET);
            break;
        case evnt_bcharger1:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSBCHARGER1SET);
            break;
        case intrpt_bcharger1:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSBCHARGER1SET);
            break;
        case evnt_bcharger2:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSBCHARGER2SET);
            break;
        case intrpt_bcharger2:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSBCHARGER2SET);
            break;
        case evnt_shphld:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSSHPHLDSET);
            break;
        case intrpt_shphld:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSSHPHLDSET);
            break;
        case evnt_vbusin0:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSVBUSIN0SET);
            break;
        case intrpt_vbusin0:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSVBUSIN0SET);
            break;
        case evnt_vbusin1:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSVBUSIN1SET);
            break;
        case intrpt_vbusin1:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSVBUSIN1SET);
            break;
        case evnt_gpio:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, EVENTSGPIOSET);
            break;
        case intrpt_gpio:
            reg_addr = NPM1300_REG_ADDR(MAIN_BASE_ADDR, INTENEVENTSGPIOSET);
            break;
    }

    // Read register value
    uint8_t reg_val=0;
    i2c_drv_read(NPM1300_I2C_ADDR, reg_addr,2,&reg_val,1);

    // Check if the field bit is set
    return (reg_val & (1 << field)) ? 1 : 0;
}

//reset reason and error logs
void npm1300_clrerr()
{
    uint8_t val=1;
    i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,TASKCLRERRLOG),2,&val,1);
}
uint8_t npm1300_rst_cause()
{
    uint8_t rs=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,RSTCAUSE),2,&rs,1);
    return rs;
}
uint8_t npm1300_chrg_err_rs()
{
    uint8_t rs=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,CHARGERERRREASON),2,&rs,1);
    return rs;
}
uint8_t npm1300_chrg_sns_rs()
{
    uint8_t rs=0;
    i2c_drv_read(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,CHARGERERRSENSOR),2,&rs,1);
    return rs;
}
void npm1300_scratch_reg(enum scratch sc,uint8_t val)
{
    switch (sc)
    {
        case scratch0:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,SCRATCH0),2,&val,1);
            break;
        case scratch1:
            i2c_drv_write(NPM1300_I2C_ADDR, NPM1300_REG_ADDR(ERRLOG_BASE_ADDR,SCRATCH1),2,&val,1);
            break;
    }
}


static float max17048_vcell_to_voltage(uint16_t raw)
{
    return raw * 0.000078125f;
}

static float max17048_soc_to_percentage(uint16_t raw)
{
    return (raw >> 8) + ((raw & 0xFF) / 256.0f);
}

esp_err_t max17048_init(void)
{
    uint8_t data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_VERSION, REG_SIZE, data, sizeof(data));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read version");
        return err;
    }
    uint16_t version = ((uint16_t)data[0] << 8) | data[1];
    ESP_LOGI(TAG, "MAX17048 Version: 0x%04x", version);
    return ESP_OK;
}

esp_err_t max17048_reset(void)
{
    uint8_t data[2] = {0x54, 0x00};
    return i2c_drv_write(MAX17048_ADDR, MAX17048_REG_CMD, REG_SIZE, data, sizeof(data));
}

esp_err_t max17048_quick_start(void)
{
    uint8_t mode_data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_MODE, REG_SIZE, mode_data, sizeof(mode_data));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read MODE register");
        return err;
    }
    uint16_t mode = ((uint16_t)mode_data[0] << 8) | mode_data[1];
    mode |= MAX17048_MODE_QUICK_START_BIT;  // Set quick start bit

    uint8_t write_data[2] = {mode >> 8, mode & 0xFF};
    return i2c_drv_write(MAX17048_ADDR, MAX17048_REG_MODE, REG_SIZE, write_data, sizeof(write_data));
}

esp_err_t max17048_read_vcell(float *voltage)
{
    if (!voltage) return ESP_ERR_INVALID_ARG;

    uint8_t data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_VCELL, REG_SIZE, data, sizeof(data));
    if (err != ESP_OK) return err;

    uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
    *voltage = max17048_vcell_to_voltage(raw);

    return ESP_OK;
}

esp_err_t max17048_read_soc(float *soc_percentage)
{
    if (!soc_percentage) return ESP_ERR_INVALID_ARG;

    uint8_t data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_SOC, REG_SIZE, data, sizeof(data));
    if (err != ESP_OK) return err;

    uint16_t raw = ((uint16_t)data[0] << 8) | data[1];
    *soc_percentage = max17048_soc_to_percentage(raw);

    return ESP_OK;
}

esp_err_t max17048_read_version(uint16_t *version)
{
    if (!version) return ESP_ERR_INVALID_ARG;

    uint8_t data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_VERSION, REG_SIZE, data, sizeof(data));
    if (err != ESP_OK) return err;

    *version = ((uint16_t)data[0] << 8) | data[1];
    return ESP_OK;
}

esp_err_t max17048_read_status(uint16_t *status)
{
    if (!status) return ESP_ERR_INVALID_ARG;

    uint8_t data[2];
    if (err != ESP_OK) return err;

    uint16_t val = ((uint16_t)data[0] << 8) | data[1];
    //*enabled = (val & MAX17048_HIBRT_EN) ? true : false;
    return ESP_OK;
}
esp_err_t max17048_set_alert_threshold(uint8_t soc_percent)
{
    if (soc_percent > 32) {
        return ESP_ERR_INVALID_ARG; // Max threshold is 32%
    }

    uint8_t data[2];
    esp_err_t err = i2c_drv_read(MAX17048_ADDR, MAX17048_REG_CONFIG, 2, data, 2);
    if (err != ESP_OK) return err;

    uint16_t config_val = ((uint16_t)data[0] << 8) | data[1];

    // Clear old ATHD bits
    config_val &= ~MAX17048_CONFIG_ATHD_MASK;

    // Set new ATHD value = 32 - soc_percent
    uint16_t new_athd = 32 - soc_percent;
    config_val |= (new_athd & MAX17048_CONFIG_ATHD_MASK);

    data[0] = (config_val >> 8) & 0xFF;
    data[1] = config_val & 0xFF;

    return i2c_drv_write(MAX17048_ADDR, MAX17048_REG_CONFIG, 2, data, 2);
}




