#ifdef SVR_OTA_ENB
#pragma GCC push_options
#pragma GCC optimize ("O0")
#endif
#ifdef WEBSOCKTE_ENABLE
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "platform_api_common.h"
#include "platform_headers.h"
#include "web_skt.h"
#include "custom_os_memory.h"
#include "dynamic_cert.h"

#define STORAGE_NAMESPACE "cert_data"
static const char *TAG = "NVS";

void  nvs_flash_drive_init()
{

    ESP_LOGI(TAG,"Entering in NVS initialization");
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        // NVS partition was truncated and needs to be erased
        // Retry nvs_flash_init
        ESP_LOGI(TAG, "Erasing NVS flash memory...");
        err = nvs_flash_erase();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "NVS flash erase failed with error 0x%x", err);

                // Handle the error as needed
            } else {
                ESP_LOGW(TAG, "NVS f_erased ok");
                err = nvs_flash_init();
            }
    }
}


// Function to check and create NVS partitions
uint8_t check_and_create_nvs_partitions() 
{
    nvs_handle_t nvs_handle;
    esp_err_t ret;
    uint8_t part_sts =PRE_FLASH;  

    // Try to open the NVS handle directly
    ret = nvs_open(STORAGE_NAMESPACE, NVS_READONLY, &nvs_handle);
    if(ret!=ESP_OK)   
    {
        //Already partition is created during flash
        ESP_LOGW(TAG,"NO Pre-Flash");

        ret = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE,&nvs_handle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG,"Err init STORAGE_NAMESPACE partition: %d", ret);
            part_sts = FLASH_ERR;  // Set status to indicate failure
            return part_sts;
        } else {
            ESP_LOGI(TAG,"STORAGE_NAMESPACE partition init success");
            part_sts=NO_PRE_FLASH;

        }

        ret = nvs_open(NVS_SERVER_PART_NAME, NVS_READWRITE, &nvs_handle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG,"NVS flash init partition is not created server : %d", ret);
            part_sts = FLASH_ERR; // Set status to indicate failure
            return part_sts;
        }
        else
        {
            ESP_LOGI(TAG, "NVS flash init partition created SERVER : %d", ret);
            part_sts=NO_PRE_FLASH;
        }

        ret = nvs_open(NVS_CLI_PART_NAME, NVS_READWRITE, &nvs_handle);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG,"NVS flash init partition is not created client: %d", ret);
            part_sts =FLASH_ERR;  // Set status to indicate failure
            return part_sts;
        }
        else
        {
            ESP_LOGI(TAG,"NVS flash init partition created client : %d", ret);
            part_sts=NO_PRE_FLASH;
        }

        ret = nvs_open(NVS_CLI_KEY_PART_NAME, NVS_READWRITE, &nvs_handle);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG,"NVS flash init partition is not created key : %d", ret);
            part_sts =FLASH_ERR; // Set status to indicate failure
            return part_sts;
        }
        else
        {
            ESP_LOGI(TAG,"NVS flash init partition created  key : %d", ret);
            part_sts=NO_PRE_FLASH;
        }
    }
    else
    {
        ESP_LOGI(TAG,"Pre-Flashed %d",ret);
    }
    return part_sts;
}

// Function to write dynamic certificate data to NVS
esp_err_t write_cert_data_to_nvs(uint8_t* cert_file_data, uint16_t  file_len, const char* partition_name) 
{
    nvs_handle_t my_handle;
    esp_err_t err;

    // Open NVS
    err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &my_handle);
    if (err != ESP_OK){
        ESP_LOGE(TAG,"NVS open Error : %d",err);
    } 
    else{
        ESP_LOGI(TAG,"NVS open success %s",STORAGE_NAMESPACE);

        // Write cert_file data to NVS
        err = nvs_set_blob(my_handle, partition_name, cert_file_data, file_len);
        if (err != ESP_OK) {
            ESP_LOGE(TAG,"NVS wrt Failed : %d",err);
            nvs_close(my_handle);
            return err;
        }
        else{
            ESP_LOGW(TAG,"NVS wrt Success : %d cert__len: %d NameSpace: %s Partition %s :",err,file_len,STORAGE_NAMESPACE,partition_name);

            // Commit the changes
            err = nvs_commit(my_handle);
            if (err != ESP_OK)
            {
                ESP_LOGE(TAG, "Error %d nvs_commit!",err);
            }
            else
            {
                ESP_LOGI(TAG, "nvs_commit success");
            }
        }

    } 
/*
    // Write cert_file data to NVS
    err = nvs_set_blob(my_handle, partition_name, cert_file_data, file_len);
    if (err != ESP_OK) {
        ESP_LOGI(TAG,"NVS write Failed : %d",err);
        nvs_close(my_handle);
        return err;
    }
    else{
        ESP_LOGI(TAG,"NVS wrtie Success : %d cert__len: %d NameSpace: %s Partition %s :",err,file_len,STORAGE_NAMESPACE,partition_name);

        // Commit the changes
        err = nvs_commit(my_handle);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Error (%s) nvs_commit!", sp_err_to_name(err));
        }
        else
        {
            ESP_LOGI(TAG, "nvs_commit success");
        }
    }  

    // Commit the changes
    //err = nvs_commit(my_handle);
*/

    // Close NVS
    nvs_close(my_handle);
    ESP_LOGI(TAG,"End NVS write");
    return err;
}

// Function to read dynamic certificate data from NVS
esp_err_t read_cert_data_from_nvs(uint8_t* data,size_t  *data_size,const char* partition_name)
{
    nvs_handle_t my_handle;
    esp_err_t err;

    //ESP_LOGI(TAG,"*************entering NVS read ************\n");
    // Open NVS
    err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &my_handle);
    // err != ESP_OK ? ESP_LOGI(TAG, "NVS open Error : %d", err) : ESP_LOGI(TAG, "NVS open success %s", STORAGE_NAMESPACE);

    if (err != ESP_OK)
    {
        ESP_LOGW(TAG,"NVS open Error : %d",err);
        return err;
    }
    else
    {
        ESP_LOGI(TAG,"NVS open success %s",STORAGE_NAMESPACE);
    }


    // Get the required size of the certificate data
    size_t required_size = 0;
    //ESP_LOGI(TAG,"*************getting_NVS_part_************\n");
    err = nvs_get_blob(my_handle, partition_name, NULL, &required_size);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) 
    {
        nvs_close(my_handle);
        ESP_LOGW(TAG,"NVS size required Fail %d",required_size);
        return err;
    }
    else
    {
        ESP_LOGI(TAG,"NVS size required  success %d",required_size);
    }

    //   ESP_LOGI(TAG,"*************reading_NVS_data************\n");
    // Read the certificate data from NVS
    //
    err = nvs_get_blob(my_handle, partition_name,data, &required_size);
    if (err != ESP_OK) 
    {
        ESP_LOGW(TAG,"NVS COPY failed %d",required_size);
        nvs_close(my_handle);
        return err;
    }
    // Close NVS and return the certificate data
    nvs_close(my_handle);
    data[required_size - 1] = '\0';
    *data_size =(uint16_t) required_size;
    /*    for(int i=0;i<required_size;i++)
          {
          printf("%c",data[i]);
          }

*/
    return ESP_OK;
}
#endif
#ifdef SVR_OTA_ENB
#pragma GCC pop_options
#endif
