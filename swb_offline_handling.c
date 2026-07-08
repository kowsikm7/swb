#ifdef SWB_MODE
#include <stdio.h> //swb_state_hndlr
#include <string.h>
#include "platform_api_common.h"
#include "platform_headers.h"
#include "swb_offline_handling.h"

#include "event_list.h"
#include "msg_ste_hdlr.h"
#include "custom_os_memory.h"
#include "nvm_common.h"
#include "msg_enc_dec.h"
#include "pair_conn.h"

//#define DEVICE_MUNF_TIME 1641031551

//#define OFFLINE_DATA_SIZE   2048
#define OFFLINE_DATA_LEN    12
#define MAX_SESSION         102
#define MULTI_MSG_LIMIT 5
const char* TAG_NAME = "SWBOFL";

uint8_t current_idx_cnt_timetrac=0xFF;
uint8_t least_idx_cnt_timetrac=0xFF;
extern time_t reboot_sys_time;
uint8_t read_current_count = 0; uint8_t roll_back_flag = 0; uint8_t max_count = MAX_SESSION_LIMIT;
static uint8_t current_least_index= 0; static uint8_t current_count = 0;
OFFLINE_STS sesson_data_index_params; 
uint32_t offline_time_stamp[MAX_USR_APP_ID+1]={0};

//static uint8_t offline_session_data[OFFLINE_DATA_SIZE]={0};

void  offline_handling(){
   
    read_from_nvm_parm((uint8_t*)&current_count,NVM_OFFLINE_CUR_IDX); 
    read_from_nvm_parm((uint8_t*)&current_least_index,NVM_OFFLINE_LEAST_IDX); 
    read_from_nvm_parm((uint8_t*)&roll_back_flag,NVM_OFFLINE_ROLLBACK_FLAG); 
    read_from_nvm_parm((uint8_t*)&sesson_data_index_params.time_stamp,NVM_OFFLINE_TIMESTAMP); 
    //read_from_nvm_parm((uint8_t*)offline_session_data,NVM_OFFLINE_DATA);
   if((current_count == 0)&& (current_least_index >= 1)) {
    read_current_count = max_count;
   }
   else{
    read_current_count = current_count;
   }


    //sesson_data_index_params.valid_cur_count = current_count;
    //sesson_data_index_params.cur_least_index = current_least_index;
    ESP_LOGW(TAG_NAME,"currt_cnt_init=%d",current_count);
    ESP_LOGW(TAG_NAME,"Least_idx_init=%d",current_least_index);
    ESP_LOGW(TAG_NAME,"Read_current_cnt_init=%d",read_current_count);
    ESP_LOGW(TAG_NAME,"Rolbck_flag_init=%d",roll_back_flag);
    ESP_LOGW(TAG_NAME,"Time_stamp_nit=%d",sesson_data_index_params.time_stamp);
//   read_and_print_all_the_flash_data_for_debug();
}
uint8_t error_check(uint16_t read_req_index){
    if(read_req_index >= MAX_SESSION_LIMIT){
        ESP_LOGW(TAG_NAME,"Read Req indx grtr than expect,req_indx=%d",read_req_index);
        return 0;
    }
    else if(((roll_back_flag==0) && (read_current_count == 0)) ||\
            ((read_req_index >=read_current_count)&&(roll_back_flag == 0))){
        ESP_LOGW(TAG_NAME,"This is not valid req %d,Val =%d read_curnt_cnt %d",roll_back_flag,read_req_index,read_current_count);
        return 0;
    } //for timestamp based concept its checked,indx based its may change
    else{
        return 1;
    }
}

uint8_t timestamp_rcvd_from_app=0XFF;

void offline_req(uint32_t last_rcvd_time_stamp,uint8_t trans_id,uint8_t intf)
{
    //ESP_LOGW(TAG_NAME,"last_rcvd_time_stamp %d",last_rcvd_time_stamp);
    uint8_t offline_app_id=get_app_id_via_intf(intf);
    if(read_time_sync_status()==1)  //time synced
    {
        uint8_t idx =get_idx_by_time_stamp(last_rcvd_time_stamp);
        ESP_LOGW(TAG_NAME,"read_req_indx %d",idx);
        if(idx!=0XFF) //no ses or invalid idx
        {
            offline_info_read_req(idx,trans_id,intf);
        }
    }
    else //if time not synced device store the app given timestamp in array
    {
        update_app_time_stamp(last_rcvd_time_stamp,offline_app_id);
        timestamp_rcvd_from_app=1;
    }
}

void update_app_time_stamp(time_t last_rcvd_time_stamp,uint8_t app_id)
{
    offline_time_stamp[app_id]=last_rcvd_time_stamp;
    ESP_LOGW(TAG_NAME,"update_app_time %d off_app_id %d\n",offline_time_stamp[app_id],app_id);
}

uint32_t get_app_time_stamp(uint8_t offline_app_id)
{
    ESP_LOGW(TAG_NAME,"offline_app_id  %d\n",offline_app_id );
    if(timestamp_rcvd_from_app!=0XFF)
    {
        ESP_LOGW(TAG_NAME,"get_app_offline_time %d\n",offline_time_stamp[offline_app_id]);
        return offline_time_stamp[offline_app_id];
    }
    else
    {
        ESP_LOGI(TAG_NAME,"dev doesn't rcvd time stamp from app");
        return timestamp_rcvd_from_app; //if app/server send msg_id 26 then only device have to store the time stamp
    }
}
uint8_t  get_idx_by_time_stamp(time_t app_req_time)
{
    uint8_t read_count_1=MAX_SESSION;
    uint8_t req_indx=0;
    uint8_t strt_indx=0XFF;
    s_conses_data *con_ses_data = custom_os_malloc((sizeof(s_conses_data))*(read_count_1));
    memset(con_ses_data,0,(sizeof(s_conses_data))*(read_count_1));
    if(con_ses_data!=NULL)
    {
        //ESP_LOGE("TIMESTAMP_RECOVERY","Mem allocated Memory address = %p",con_ses_data);
        read_data(req_indx,con_ses_data,MAX_SESSION); // from zero to last indx

        s_conses_data *con_ses_ptr = (s_conses_data*)(con_ses_data);
        uint8_t data_get=0;
        int8_t count_check_flg=-1;
        if(current_count >0)
        {
            count_check_flg=current_count-1;
        }
        else if(current_count==0)
        {
            if(roll_back_flag)
            {
                count_check_flg=MAX_SESSION_LIMIT-1;
            }
            else
            {
                //ESP_LOGI(TAG_NAME,"no_ses_happend");
            }
        }
        if(count_check_flg!=-1)
        {
            if(app_req_time == 0)
            {
                if((roll_back_flag)&&(current_count>=1))
                {
                    strt_indx=current_count+1;
                }
                else
                {
                    strt_indx=0;
                }
            }
            else
            {
                for(int i=count_check_flg;i>=0;i--)
                {
                    if((con_ses_ptr[i].cons_time + con_ses_ptr[i].dur) <= app_req_time)
                    {
                        data_get=1;
                        if(count_check_flg!=i)
                        {
                            strt_indx=i+1;
                        }
                        ESP_LOGI(TAG_NAME,"con_ses_time_and_dur %ld i val %d\n ",con_ses_ptr[i].cons_time+ con_ses_ptr[i].dur,i);

                        break;
                    }
                    else
                    {
                        ESP_LOGI(TAG_NAME,"con ses grtr than app ses\n");

                    }

                }
                if(!data_get)
                {
                    for(int i=MAX_SESSION_LIMIT-1;i>=current_count;i--)
                    {
                        if((con_ses_ptr[i].cons_time+con_ses_ptr[i].dur)<= app_req_time)
                        {
                            ESP_LOGI(TAG_NAME,"con ses found in second loop %d\n",i);
                            strt_indx=i+1;
                            ESP_LOGI(TAG_NAME,"srt_indx in scnd loop %d\n",strt_indx);
                            break;
                        }
                        else
                        {
                            if(roll_back_flag)
                            {
                                ESP_LOGI(TAG_NAME,"rollbac set in  second loop\n");
                                strt_indx=current_count+1;
                                break;
                            }
                            else
                            {
                                ESP_LOGI(TAG_NAME,"error: indx not found in second loop\n");
                            }
                        }
                    }

                }
            }
        }
        custom_os_free(con_ses_ptr);
        con_ses_ptr=NULL;
        if(strt_indx!=0XFF)
        {
            strt_indx=strt_indx%MAX_SESSION_LIMIT;
        }
    }
    else
    {
        ESP_LOGW(TAG_NAME,"memry_not_avail_ses");
    }

    return strt_indx; 
}
void offline_info_read_req(uint16_t read_req_index,uint8_t transaction_id,uint8_t intfce_type)
{
    if(error_check(read_req_index)){
        uint8_t read_count = 0;
        read_current_count = (read_current_count <= read_req_index) ? read_current_count + max_count:read_current_count;
        read_count = read_current_count - read_req_index;

        if(read_count > 0){
            s_conses_data *con_data = custom_os_malloc((sizeof(s_conses_data))*(read_count));
            //memset(con_data,0,(sizeof(s_conses_data))*(read_count));
            ESP_LOGI(TAG_NAME,"Memory allocated Read count = %d, Memory address = %p",read_count,con_data);
            if(con_data!= NULL){
                check_for_index_and_prcs(con_data,read_req_index,transaction_id,intfce_type,read_count);
                ESP_LOGI(TAG_NAME,"Offline Dta processes Read count = %d, Memory address = %p",read_count,con_data);
                custom_os_free(con_data);
                ESP_LOGI(TAG_NAME,"Memory free success Read count = %d, Memory address = %p",read_count,con_data);
            }
            else{
                ESP_LOGE(TAG_NAME,"Read count = %d Memory allocation failed, Memory address = %p",read_count,con_data);
            }

        }
        else{
            ESP_LOGE(TAG_NAME,"Read count = %d no memory allocation processed",read_count);
        }
    }
}

uint8_t notify_trac=0;

void device_offline_data_check(uint8_t trans_id,uint8_t intf,uint8_t state)
{
    nvm_parameter_read(NVM_DATA,NVM_CURR_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_CURR_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&current_idx_cnt_timetrac);
    nvm_parameter_read(NVM_DATA,NVM_LEAST_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_LEAST_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&least_idx_cnt_timetrac);
    if(((current_count!=current_idx_cnt_timetrac)&&(current_idx_cnt_timetrac!=0xFF))||\
                            ((least_idx_cnt_timetrac!=current_least_index)&&(least_idx_cnt_timetrac!=0xFF)))
    {
        ESP_LOGW("TIMESTAMP_RECOVERY","querry resp not send to app");
        notify_trac=1;
    }
    else
    {
       if((state==1)&&(notify_trac==0))
       {
        ESP_LOGW("TIMESTAMP_RECOVERY","notify skipped");
        //skip the notify 
       }
       else
       {
           ESP_LOGW("OFFLINE","offline data sent init");
           offline_querry_response(trans_id,intf);
           notify_trac=0;
       }
    }
}


void store_current_index_for_invalid_time_trac(uint8_t type)
{
    uint8_t read_current_count;
    if(type==1)
    {
      least_idx_cnt_timetrac=current_least_index;
      current_idx_cnt_timetrac=current_count;//TBD curr count + 1
        nvm_parameter_write(NVM_DATA,NVM_CURR_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_CURR_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&current_idx_cnt_timetrac);
        nvm_parameter_write(NVM_DATA,NVM_LEAST_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_LEAST_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&least_idx_cnt_timetrac);
        ESP_LOGW(TAG_NAME,"strd current_idx_cnt_timetrac %d",current_idx_cnt_timetrac);
    }
    else
    {
        nvm_parameter_read(NVM_DATA,NVM_CURR_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_CURR_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&current_idx_cnt_timetrac);
        nvm_parameter_read(NVM_DATA,NVM_LEAST_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_LEAST_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&least_idx_cnt_timetrac);
       
       read_from_nvm_parm((uint8_t*)&current_count,NVM_OFFLINE_CUR_IDX); 
        ESP_LOGI("TIMESTAMP_RECOVERY","store index in else after nvm  %d\n",current_count);
        if(((current_count!=current_idx_cnt_timetrac)&&(current_idx_cnt_timetrac!=0xFF))||\
                ((least_idx_cnt_timetrac!=current_least_index)&&(least_idx_cnt_timetrac!=0xFF)))
        {
           // read_and_print_all_the_flash_data_for_debug();

            uint8_t read_count=0;

            if((current_idx_cnt_timetrac < current_count)&&((current_least_index-least_idx_cnt_timetrac)==1))
            {
                ESP_LOGI(TAG_NAME," in current indx count 1 ");
               read_count=max_count;
               current_idx_cnt_timetrac=current_count;
            }
            else if((current_idx_cnt_timetrac >= current_count)&&((current_least_index-least_idx_cnt_timetrac)==1))
            {
                ESP_LOGI(TAG_NAME," in current indx count 2");
                read_current_count=current_count;
                read_current_count=(read_current_count <= current_idx_cnt_timetrac) ? read_current_count+max_count:read_current_count;
                read_count=read_current_count - current_idx_cnt_timetrac;
            }
            else if( (current_least_index-least_idx_cnt_timetrac)>1)
            {
                ESP_LOGI(TAG_NAME," in current indx count 3 ");
                read_count=max_count;
                current_idx_cnt_timetrac=current_count;
            }
            else
            {
                ESP_LOGI(TAG_NAME," in current indx count 4 ");
                read_current_count=current_count;
                read_current_count=(read_current_count <= current_idx_cnt_timetrac) ? read_current_count+max_count:read_current_count;
                read_count=read_current_count - current_idx_cnt_timetrac;
            }

            ESP_LOGI("TIMESTAMP_RECOVERY","cur_cnt %d current_idx_cnt_timetrac %d current_least_index %d",current_count,current_idx_cnt_timetrac,current_least_index);
            ESP_LOGI("TIMESTAMP_RECOVERY","least_idx_cnt_timetrac %d read_count %d",least_idx_cnt_timetrac,read_count);
            if(read_count > 0)
            {
                s_conses_data *con_ses_data = custom_os_malloc((sizeof(s_conses_data))*(read_count));
                //memset(con_ses_data,0,(sizeof(s_conses_data))*(read_count));
                ESP_LOGE("TIMESTAMP_RECOVERY","Memory allocated Memory address = %p",con_ses_data);

                read_data(current_idx_cnt_timetrac,con_ses_data,read_count);

                s_conses_data *cnt_session_data;
                cnt_session_data = (s_conses_data*)(con_ses_data);
                uint8_t write_index=current_idx_cnt_timetrac;
               //uint16_t offline_buff_index=0;
                for(int i = 0; i < read_count; i++)
                {
                 // offline_buff_index = (write_index*OFFLINE_DATA_LEN);
                    if(cnt_session_data[i].cons_time < DEVICE_MUNF_TIME)
                    {
                         ESP_LOGI(TAG_NAME,"before resync con time stamp %ld dur %d",cnt_session_data[i].cons_time,cnt_session_data[i].dur);
                        cnt_session_data[i].cons_time =get_time() - (reboot_sys_time - cnt_session_data[i].cons_time);
                        ESP_LOGI("TIMESTAMP_RECOVERY","usg offline data = %ld reboot_sys_time=%ld"\
                                ,cnt_session_data[i].cons_time,reboot_sys_time);
                        //memcpy(&offline_session_data[offline_buff_index],&cnt_session_data[i],OFFLINE_DATA_LEN);
                        nvm_parameter_write(NVM_DATA, NVM_SESSION_IDX_0 + write_index,\
                                read_len_from_nvm_idf(NVM_SESSION_IDX_0 + write_index,NVM_DATA),(uint8_t*)&cnt_session_data[i]);
                    }
                    write_index++;
                    if(write_index >= max_count)
                        write_index = 0;
                }

                //read_and_print_all_the_flash_data_for_debug();
                //update_nvm_parm((uint8_t*)offline_session_data,NVM_OFFLINE_DATA);
                update_session_time_stamp(get_time());
                custom_os_free(con_ses_data);
                nvm_commit(NVM_DATA);
            }
            else
            {
                ESP_LOGE(TAG_NAME,"read count is invalid");
            }
            current_idx_cnt_timetrac=0xFF;
            least_idx_cnt_timetrac=0xFF;
        }
        else
        {
            ESP_LOGW("TIMESTAMP_RECOVERY","invalid-- cur_cnt %d current_idx_cnt_timetrac %d not matched. no action needed",\
                    current_count,current_idx_cnt_timetrac);
        }
        current_idx_cnt_timetrac=0xFF;
        least_idx_cnt_timetrac=0xFF;
        nvm_parameter_write(NVM_DATA,NVM_CURR_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_CURR_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&current_idx_cnt_timetrac);
        nvm_parameter_write(NVM_DATA,NVM_LEAST_IDX_TIME_TRAC,read_len_from_nvm_idf(NVM_LEAST_IDX_TIME_TRAC, NVM_DATA),(uint8_t*)&least_idx_cnt_timetrac);
    }
}

/*
void read_and_print_all_the_flash_data_for_debug()
{


    USAGE_SESSION *gysr_log_ptr = custom_os_malloc((sizeof(USAGE_SESSION))*(10));
    memset(gysr_log_ptr,0,(sizeof(USAGE_SESSION))*(10));
    ESP_LOGE("TIMESTAMP_RECOVERY","Memory allocated Memory address = %p\n",gysr_log_ptr);

    read_data(0,gysr_log_ptr,10);

    GEEZER_SESSION_1 *socket_session_data_1;
    socket_session_data_1 = (GEEZER_SESSION_1*)(gysr_log_ptr);
    USAGE_SESSION *usage_session_sts;
    usage_session_sts = (USAGE_SESSION*)(gysr_log_ptr);

    for(int i = 0; i < 10; i++)
    {
        if((usage_session_sts[i].session_id) & U_SESSION) //U_session Need to check
        {
            ESP_LOGI(TAG_NAME,"usg index %d g_start_t %ld t_start_t %ld total_vol %d usg_dur %d app_id %d\n",i,usage_session_sts[i].geezer_start_time,usage_session_sts[i].tap_open_time,usage_session_sts[i].total_volume,usage_session_sts[i].usg_duration,usage_session_sts[i].app_id);
        }
        else if((socket_session_data_1[i].session_id) & S_SESSION) //E_session bit need to check
        {
            ESP_LOGI(TAG_NAME,"gysr index %d r_start_t %ld gysr_dur %d total_energy %d app_id %d \n",i,socket_session_data_1[i].relay_start_time,socket_session_data_1[i].duration,socket_session_data_1[i].total_energy,socket_session_data_1[i].app_id);
        }
    }
    custom_os_free(gysr_log_ptr);
}
*/

void check_for_index_and_prcs(void* con_data,uint16_t read_req_index,uint8_t transaction_id,uint8_t intfce_type,uint8_t read_count)
{

    read_data(read_req_index,con_data,read_count);
    ESP_LOGI(TAG_NAME,"No of Date to Send = %d", read_count);
    s_conses_data *session_data = (s_conses_data*)(con_data);

    for( int i=0;i<read_count;i++)
    {
        ESP_LOGI(TAG_NAME,"cons_qnty %d  cons_time %ld  duration %d\n",session_data[i].cons_qty,session_data[i].cons_time,session_data[i].dur);
    }
#if 0
    for(int i = 0; i < read_count; i++)
    {
        con_ses_data((uint8_t*)&session_data[i],CON_SES_DATA,sizeof(s_conses_data),transaction_id,intfce_type,0);
        ESP_LOGE(TAG_NAME,"CONTINER session send successfully");
    }
#endif
    multi_pack_data_send(con_data,read_req_index,transaction_id,intfce_type,read_count);

}


void get_current_ofline_info(uint8_t* ptr)
{
    sesson_data_index_params.time_stamp=get_time();
    ptr[0] = sesson_data_index_params.time_stamp  & 0xFF;
    ptr[1] = (sesson_data_index_params.time_stamp & 0xFF00)>>8;
    ptr[2] = (sesson_data_index_params.time_stamp & 0xFF0000)>>16;
    ptr[3] = (sesson_data_index_params.time_stamp & 0xFF000000)>>24;
    //ESP_LOGW(TAG_NAME,"offline: Time Stamp = %d valid current count = %d curent least index = %d",sesson_data_index_params.time_stamp,sesson_data_index_params.valid_cur_count, sesson_data_index_params.cur_least_index);
    ESP_LOGW(TAG_NAME,"offline: Time Stamp = %d",sesson_data_index_params.time_stamp);
}


void update_session_time_stamp(uint32_t stop_time){

    sesson_data_index_params.time_stamp = stop_time;
    update_nvm_parm((uint8_t*)&sesson_data_index_params.time_stamp, NVM_OFFLINE_TIMESTAMP);
}

void update_current_session_values(uint32_t gysr_stop_time){

    sesson_data_index_params.time_stamp = gysr_stop_time; 
    update_nvm_parm((uint8_t*)&sesson_data_index_params.time_stamp, NVM_OFFLINE_TIMESTAMP);
    /*   
     time_t gysr_start_time = get_gysr_start_time();
     time_t gysr_dur =  get_time() - gysr_start_time();
     socket_session_data.relay_start_time=gysr_start_time;
     socket_session_data.duration= gysr_dur;
     socket_session_data.total_energy=enrg_consumption_per_session()/1000;
     socket_session_data.app_id=read_app_id();
     ESP_LOGI(TAG_GEYSER,"Off time=%ld",gysr_stop_time);
     ESP_LOGI(TAG_GEYSER,"ON DURATION=%hu Seconds",socket_session_data.duration);
     ESP_LOGI(TAG_GEYSER,"ENERGY CONSUMED ===%hu watt hrs",socket_session_data.total_energy);
     */
}

void write_data(void* session_data, uint8_t start_from_zero){
   uint8_t write_index = current_count;//start_from_zero ? (start_from_zero-1) : (NVM_SESSION_IDX_0 + current_count);
   nvm_parameter_write(NVM_DATA, NVM_SESSION_IDX_0 + write_index,\
            read_len_from_nvm_idf(NVM_SESSION_IDX_0 + write_index,NVM_DATA),(uint8_t*)session_data);

   ESP_LOGI(TAG_NAME,"offline write index %d",write_index);
#if 0
    uint16_t write_index;
    write_index = (current_count * OFFLINE_DATA_LEN);
    memcpy(&offline_session_data[write_index],(uint8_t*)session_data,OFFLINE_DATA_LEN);
    update_nvm_parm((uint8_t*)offline_session_data,NVM_OFFLINE_DATA);
#endif
    //ESP_LOGI(TAG_NAME,"Gysr Log write Value is = %d\n",(int)session_data->relay_start_time);
    // ESP_LOGI(TAG_NAME,"Gysr Log write Value is = %d\n",(int)session_data->duration);


    if(start_from_zero){
        return;
    }
    if(current_count>=max_count) // fall back for if count is 10 at a device is restart. data read from flash and store in the flash
    {
      current_count=0;
      roll_back_flag = 1;
    }

    current_count++;
    read_current_count = current_count; // TBD
    //sesson_data_index_params.valid_cur_count = current_count;

    if(current_count >= max_count){
        roll_back_flag = 1; // need to store in NVM
        current_count = 0;
    }


    if((roll_back_flag==1) && (current_count == 1)){
        current_least_index++;
        //sesson_data_index_params.cur_least_index = current_least_index;
        if(current_least_index >= max_count - 1){
            current_least_index = 0;
        }
    }
    else {
        //sesson_data_index_params.cur_least_index = current_least_index;
    }
    
    update_nvm_parm((uint8_t*)&current_count,NVM_OFFLINE_CUR_IDX);
    update_nvm_parm((uint8_t*)&current_least_index,NVM_OFFLINE_LEAST_IDX);
    update_nvm_parm((uint8_t*)&roll_back_flag, NVM_OFFLINE_ROLLBACK_FLAG);
    nvm_commit(NVM_DATA);
    ESP_LOGI(TAG_NAME,"current_count=%d",current_count);
    //ESP_LOGI(TAG_NAME,"current_count=%d current_least_index=%d",sesson_data_index_params.valid_cur_count,sesson_data_index_params.cur_least_index);

 //  read_and_print_all_the_flash_data_for_debug();
}
void update_nvm_parm(uint8_t* param, uint8_t index){
    nvm_parameter_write(NVM_DATA, index,\
            read_len_from_nvm_idf(index,NVM_DATA),(uint8_t*)param);

}
void read_from_nvm_parm(uint8_t* param, uint8_t index){
    nvm_parameter_read(NVM_DATA, index,\
            read_len_from_nvm_idf(index,NVM_DATA),(uint8_t*)param);

}




void read_data(uint8_t read_req_index, void* con_ses_data, uint8_t read_count){
    if(read_req_index > MAX_SESSION_LIMIT){
        return;
    }
    uint8_t read_index = 0;    uint8_t current_valid_index = 0;
    current_valid_index = read_req_index;
    if(current_valid_index >= max_count){
        current_valid_index = 0;
    }
    //uint16_t offline_local_indx=0;
    s_conses_data *cnt_session_data;
    cnt_session_data = (s_conses_data*)(con_ses_data);
    while(read_count > 0){
    nvm_parameter_read(NVM_DATA,(NVM_SESSION_IDX_0 + (current_valid_index)),\
                read_len_from_nvm_idf(NVM_SESSION_IDX_0 + current_valid_index,NVM_DATA),(uint8_t*)&cnt_session_data[read_index]);        
#if 0
        offline_local_indx = (current_valid_index * OFFLINE_DATA_LEN);
        memcpy((uint8_t*)&cnt_session_data[read_index],&offline_session_data[offline_local_indx],OFFLINE_DATA_LEN);
        //ESP_LOGI(TAG_NAME,"Read fro con log prt duration = %d",(int)(&cnt_session_data[read_index]));//->usg_duration);
#endif
        current_valid_index++; read_count--; read_index++;
        if(current_valid_index >= max_count){
            current_valid_index = 0;
        }
    }
}
void multi_pack_data_send(void* con_ses_ptr,uint16_t read_req_index,uint8_t trans_id,uint8_t intf,uint8_t read_count)
{
    uint8_t drv_flag=0;
    uint8_t nxt_count=read_count;
    s_conses_data *ses_data = (s_conses_data*)(con_ses_ptr);
    while(nxt_count)
    {
        nxt_count=0;
        if(read_count > MULTI_MSG_LIMIT ) //multi msg limit
        {
            ESP_LOGE(TAG_NAME,"Invalid Read_count:%d",read_count);
            nxt_count=read_count-MULTI_MSG_LIMIT;
            read_count=MULTI_MSG_LIMIT;
        }
        uint8_t size=read_count;
        if(size % 2)
        {
            ESP_LOGW(TAG_NAME, " memory allocation size is unaligned, %d ", size);
            size = size + 1;
        }
        uint8_t len = ((sizeof(s_conses_data))+2);
        uint8_t* ptr =enc_alloc_mem((size*len));//hdr
        uint8_t start_of_pld=0;
        uint8_t msg_len=sizeof(s_conses_data);
        ESP_LOGI(TAG_NAME," msg len %d",msg_len);
        if(read_count%2)
        {
            start_of_pld=((read_count-1)*2)+2;
            ptr[start_of_pld]=0;
            ptr[start_of_pld+1]=0;
            start_of_pld=start_of_pld+2;
        }
        else
        {
            start_of_pld=(read_count*2);
        }
        for(int i=0; i<read_count; i++){
            ptr[(i*2)] = CON_SES_DATA;
            ptr[(i*2)+1] = msg_len>>2;
            memcpy(ptr+start_of_pld,ses_data,(msg_len));
            start_of_pld = start_of_pld +(msg_len);
            ses_data++;
        }
        ESP_LOGI(TAG_NAME,"read_count %d  msg_len with word allign  %d\n",read_count,(msg_len>>2));
        /*for(int i=0;i<start_of_pld;i++)
          {
          printf("payload in ofln msg  : %d\n",ptr[i]);
          }*/
        send_frame_tx_thread(ptr,trans_id,read_count,start_of_pld+4,drv_flag,intf,1,1);
        read_count=nxt_count;
    }
}

#endif
