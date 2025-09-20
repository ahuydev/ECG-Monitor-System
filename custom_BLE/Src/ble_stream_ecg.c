/* ble_stream_ecg.c - Gửi dữ liệu BLE dài (ECG) bằng cơ chế notify ở cuối */

#include "custom_stm.h"
#include "app_ble.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include "ble_stream_ecg.h"


#define ADC_BUF_LEN 384
extern volatile uint8_t notify_enabled;
extern uint16_t Connection_Handle;
extern uint16_t Patientmonitor_Service_Handle;
extern uint16_t ECG_Char_Handle;
extern uint16_t adc_buf[ADC_BUF_LEN];
extern uint16_t adc_buf_copy[ADC_BUF_LEN];

extern float ECG_Filtered[ADC_BUF_LEN];
extern float ECG_Amplitude[ADC_BUF_LEN];
extern uint8_t HR_Char_Handle;

extern uint8_t isBleConnected;
//extern uint8_t Fall_Char_Handle;



//void send_Fall_data(uint8_t *payload){
//
//	tBleStatus ret = aci_gatt_update_char_value_ext(
//			        Connection_Handle,
//			        Patientmonitor_Service_Handle,
//					Fall_Char_Handle,
//			        1,            // notify
//					1,          // tổng chiều dài cần gửi
//			        0,          // offset
//			        1,          // độ dài phần này
//					payload  // dữ liệu
//			    );
//}



void send_HR_data(uint8_t *payload){
	tBleStatus ret = aci_gatt_update_char_value_ext(
		        Connection_Handle,
		        Patientmonitor_Service_Handle,
				HR_Char_Handle,
		        1,            // notify
				1,          // tổng chiều dài cần gửi
		        0,          // offset
		        1,          // độ dài phần này
				payload  // dữ liệu
		    );
	if (ret != BLE_STATUS_SUCCESS) {
	  // log lỗi hoặc retry
		printf("Send HR failed, Error code: 0x%02X\n", ret);

	}
}

/* Biến quản lý dòng dữ liệu đang gửi */
void test_ble_send_payload(void)
{
    uint16_t test_payload[384];

    // Gán 1 cho phần đầu
    for (int i = 0; i < 255; i++) {
        test_payload[i] = 5;
    }

    // Gán 2 cho phần còn lại
    for (int i = 255; i < 384; i++) {
        test_payload[i] = 2;
    }

    // Chuyển sang mảng uint8_t
    uint8_t ecg_buf[768];
    Convert_U16_To_U8(test_payload, ecg_buf, 384);

    // Gửi part 1 (509 byte) - không notify
    Custom_STM_App_Update_Char_Ext(Connection_Handle,
                                   CUSTOM_STM_ECG,
                                   ecg_buf);  // SizeEcg = 509

    // Gửi part 2 (275 byte) - notify


    tBleStatus ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        0,            // notify
		275,          // tổng chiều dài cần gửi
        0,          // offset
        243,          // độ dài phần này
        ecg_buf+508  // dữ liệu
    );
     ret = aci_gatt_update_char_value_ext(
            Connection_Handle,
            Patientmonitor_Service_Handle,
            ECG_Char_Handle,
            1,            // notify
    		275,          // tổng chiều dài cần gửi
            243,          // offset
            275-242,          // độ dài phần này
            ecg_buf+508+243  // dữ liệu
        );
}


void Convert_U16_To_U8(uint16_t *src, uint8_t *dest, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++) {
        dest[2 * i]     = (uint8_t)(src[i] & 0xFF);       // Byte thấp
        dest[2 * i + 1] = (uint8_t)((src[i] >> 8) & 0xFF); // Byte cao
    }
}



void send_ECG_data(void)
{
    uint8_t ecg_buf[768];
    Convert_U16_To_U8(ECG_Filtered, ecg_buf, 384); // 384 mẫu -> 768 byte

    // --- GÓI 1: chứa 256 mẫu đầu tiên (512 byte) + header (1 byte) ---
    uint8_t packet1[513];
    packet1[0] = 0x01; // header chỉ gói 1
    memcpy(packet1[1], ecg_buf, 512);

    // Gửi gói 1 (không notify)




    Custom_STM_App_Update_Char_Ext(
        Connection_Handle,
        CUSTOM_STM_ECG,
        packet1 // gửi 513 byte gồm header + data
    );

    // --- GÓI 2: chứa 128 mẫu cuối cùng (256 byte) + header (1 byte) ---
    uint8_t packet2[257];
    packet2[0] = 0x02; // header chỉ gói 2
    memcpy(packet2[1], ecg_buf + 512, 256); // gửi phần còn lại

    // Gửi gói 2 (notify = 1)
    tBleStatus ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        1,              // notify enabled
        257,            // tổng chiều dài
        0,              // offset
        243,            // chunk đầu tiên (MTU limit)
        packet2
    );
    if (ret != BLE_STATUS_SUCCESS) {
    	  // log lỗi hoặc retry
    		printf("Send ECG 1 failed, Error code: 0x%02X\n", ret);

    	}
    ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        1,              // notify enabled
        257,            // tổng chiều dài
        243,            // offset
        14,             // phần còn lại (257 - 243)
        packet2 + 243
    );
    if (ret != BLE_STATUS_SUCCESS) {
    	  // log lỗi hoặc retry
    		printf("Send ECG 2 failed, Error code: 0x%02X\n", ret);

    	}
}


//void Convert_Float_To_U8(const float* src, uint8_t* dest, uint16_t length)
//{
//    for (uint16_t i = 0; i < length; i++) {
//        union {
//            float f;
//            uint8_t bytes[4];
//        } u;
//        u.f = src[i];
//        dest[i * 4 + 0] = u.bytes[0];
//        dest[i * 4 + 1] = u.bytes[1];
//        dest[i * 4 + 2] = u.bytes[2];
//        dest[i * 4 + 3] = u.bytes[3];
//    }
//}
void Convert_Float_To_U8(const float* src, uint8_t* dest, uint16_t length)
{
    for (uint16_t i = 0; i < length; i++) {
        union {
            float f;
            uint8_t bytes[4];
        } u;
        u.f = src[i];
        dest[i * 4 + 0] = u.bytes[0];
        dest[i * 4 + 1] = u.bytes[1];
        dest[i * 4 + 2] = u.bytes[2];
        dest[i * 4 + 3] = u.bytes[3];
    }
}

void test_send_ECG_data(void)
{
//	uint16_t test_ecg[384];
	uint8_t ecg_buf[768];
//	for (int i = 0; i < 384; i++) {
//		test_ecg[i] = 0x00FF;
//	}
//    for (int i = 0; i < 509; i++) {
//    	ecg_buf[i] = 0xFF;
//    }
//    for (int i = 509; i < 769; i++) {
//        	ecg_buf[i] = 0xDD;
//        }

    Convert_U16_To_U8(adc_buf_copy, ecg_buf, 384); // 384 mẫu -> 768 byte

    // --- GÓI 1: chứa 256 mẫu đầu tiên (512 byte) + header (1 byte) ---
    uint8_t packet1[509];
    packet1[0] = 0x01; // header chỉ gói 1
    memcpy(&packet1[1], ecg_buf, 508);
//    for (int i = 1; i < 512; i++) {
//    	packet1[i] = 0xFF;
//    }
    // Gửi gói 1 (không notify)




    Custom_STM_App_Update_Char_Ext(
        Connection_Handle,
        CUSTOM_STM_ECG,
		packet1 // gửi 509 byte gồm header + data
    );
//    for (int i = 0; i < 100; i++) {
//    	    	  printf("packet1[%d] = 0x%2x\n",i, packet1[i]);
//
//    	      }
    // --- GÓI 2: chứa 128 mẫu cuối cùng (256 byte) + header (1 byte) ---
    uint8_t packet2[261];
    packet2[0] = 0x02; // header chỉ gói 2
    memcpy(&packet2[1], ecg_buf + 508, 260); // gửi phần còn lại
//    for (int i = 0; i < 261; i++) {
//        	    	  printf("packet2[%d] = 0x%2x\n",i, packet2[i]);
//        	      }

    // Gửi gói 2 (notify = 1)
    tBleStatus ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        0,              // notify enabled
        261,            // tổng chiều dài
        0,              // offset
        243,            // chunk đầu tiên (MTU limit)
        packet2
    );

    ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        1,              // notify enabled
        261,            // tổng chiều dài
        243,            // offset
        261-243,             // phần còn lại (257 - 243)
        packet2 + 243
    );
}
void test_send_ECG_data2(void)
{
	if (isBleConnected == 0) return;
//	uint16_t test_ecg[384];
	uint8_t ecg_buf[384*4];
//	float test_ecg[384];
//	for (int i = 0; i < 384; i++) {
//		test_ecg[i] = 15.6;
//	}

	Convert_Float_To_U8(ECG_Amplitude, ecg_buf, 384);

    uint8_t packet1[385];
    packet1[0] = 0; // header chỉ gói 1
    memcpy(&packet1[1], ecg_buf, 384);

    uint8_t packet2[385];
    packet2[0] = 1; // header chỉ gói 2
    memcpy(&packet2[1], ecg_buf + 384, 384);

    uint8_t packet3[385];
    packet3[0] = 2; // header chỉ gói 3
    memcpy(&packet3[1], ecg_buf + 384*2, 384);

    uint8_t packet4[385];
    packet4[0] = 3; // header chỉ gói 4
    memcpy(&packet4[1], ecg_buf + 384*3, 384);


    // PACKET 1  chunk 1

    tBleStatus ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        0,              // notify enabled
        385,            // tổng chiều dài
        0,              // offset
        243,            // chunk đầu tiên (MTU limit)
        packet1
    );
    if (ret != BLE_STATUS_SUCCESS) {
         // log lỗi hoặc retry
         printf("Send packet 1 failed, Error code: 0x%02X\n", ret);

    }else{
    	printf("Send CHUNK 1 packet 1: OK\n");
    }
    // PACKET 1  chunk 2
    ret = aci_gatt_update_char_value_ext(
            Connection_Handle,
            Patientmonitor_Service_Handle,
            ECG_Char_Handle,
            1,              // notify enabled
            385,            // tổng chiều dài
            243,              // offset
            385-243,            // chunk đầu tiên (MTU limit)
            packet1+243
        );
    if (ret != BLE_STATUS_SUCCESS) {
         // log lỗi hoặc retry
        printf("Send CHUNK 1 packet 1 failed, Error code: 0x%02X\n", ret);
    }else{
    	printf("Send CHUNK 2 packet 1: OK\n");
    }



    // PACKET 2  chunk 1

    ret = aci_gatt_update_char_value_ext(
            Connection_Handle,
            Patientmonitor_Service_Handle,
            ECG_Char_Handle,
            0,              // notify enabled
            385,            // tổng chiều dài
            0,              // offset
            243,            // chunk đầu tiên (MTU limit)
            packet2
        );
        if (ret != BLE_STATUS_SUCCESS) {
             // log lỗi hoặc retry
             printf("Send CHUNK 1 packet 2 failed, Error code: 0x%02X\n", ret);

        }else{
        	printf("Send CHUNK 1 packet 2: OK\n");
        }

        // PACKET 2  chunk 2

     ret = aci_gatt_update_char_value_ext(
                Connection_Handle,
                Patientmonitor_Service_Handle,
                ECG_Char_Handle,
                1,              // notify enabled
                385,            // tổng chiều dài
                243,              // offset
                385-243,            // chunk đầu tiên (MTU limit)
                packet2+243
            );
        if (ret != BLE_STATUS_SUCCESS) {
             // log lỗi hoặc retry
            printf("Send CHUNK 2 packet 2 failed, Error code: 0x%02X\n", ret);
        }else{
        	printf("Send CHUNK 2 packet 2: OK\n");
        }

     // PACKET 3  chunk 1
        ret = aci_gatt_update_char_value_ext(
                Connection_Handle,
                Patientmonitor_Service_Handle,
                ECG_Char_Handle,
                0,              // notify enabled
                385,            // tổng chiều dài
                0,              // offset
                243,            // chunk đầu tiên (MTU limit)
                packet3
            );
            if (ret != BLE_STATUS_SUCCESS) {
                 // log lỗi hoặc retry
                 printf("Send CHUNK 1 packet 3 failed, Error code: 0x%02X\n", ret);

            }else{
            	printf("Send CHUNK 1 packet 3: OK\n");
            }
            // PACKET 3  chunk 2
            ret = aci_gatt_update_char_value_ext(
                            Connection_Handle,
                            Patientmonitor_Service_Handle,
                            ECG_Char_Handle,
                            1,              // notify enabled
                            385,            // tổng chiều dài
                            243,              // offset
                            385-243,            // chunk đầu tiên (MTU limit)
                            packet3+243
                        );
                    if (ret != BLE_STATUS_SUCCESS) {
                         // log lỗi hoặc retry
                        printf("Send CHUNK 2 packet 3 failed, Error code: 0x%02X\n", ret);
                    }else{
                    	printf("Send CHUNK 2 packet 3: OK\n");
                    }




                    // PACKET 4  chunk 1
                           ret = aci_gatt_update_char_value_ext(
                                   Connection_Handle,
                                   Patientmonitor_Service_Handle,
                                   ECG_Char_Handle,
                                   0,              // notify enabled
                                   385,            // tổng chiều dài
                                   0,              // offset
                                   243,            // chunk đầu tiên (MTU limit)
                                   packet4
                               );
                               if (ret != BLE_STATUS_SUCCESS) {
                                    // log lỗi hoặc retry
                                    printf("Send CHUNK 1 packet 4 failed, Error code: 0x%02X\n", ret);

                               }else{
                               	printf("Send CHUNK 1 packet 4: OK\n");
                               }
                               // PACKET 3  chunk 2
                               ret = aci_gatt_update_char_value_ext(
                                               Connection_Handle,
                                               Patientmonitor_Service_Handle,
                                               ECG_Char_Handle,
                                               1,              // notify enabled
                                               385,            // tổng chiều dài
                                               243,              // offset
                                               385-243,            // chunk đầu tiên (MTU limit)
                                               packet4+243
                                           );
                                       if (ret != BLE_STATUS_SUCCESS) {
                                            // log lỗi hoặc retry
                                           printf("Send CHUNK 2 packet 4 failed, Error code: 0x%02X\n", ret);
                                       }else{
                                       	printf("Send CHUNK 2 packet 4: OK\n");
                                       }
}


extern uint32_t ecg_timestamp_us;


void Send_ECG_data2(void)
{
	if (isBleConnected == 0) return;

	uint8_t ecg_buf[384*4];

	Convert_Float_To_U8(ECG_Amplitude, ecg_buf, 384);

    uint8_t packet1[389];
    packet1[0] = 0; // header chỉ gói 1

    // Gắn timestamp little endian tại byte 1–4
    packet1[1] = (uint8_t)(ecg_timestamp_us & 0xFF);
    packet1[2] = (uint8_t)((ecg_timestamp_us >> 8) & 0xFF);
    packet1[3] = (uint8_t)((ecg_timestamp_us >> 16) & 0xFF);
    packet1[4] = (uint8_t)((ecg_timestamp_us >> 24) & 0xFF);


    memcpy(&packet1[5], ecg_buf, 384);

    uint8_t packet2[385];
    packet2[0] = 1; // header chỉ gói 2
    memcpy(&packet2[1], ecg_buf + 384, 384);

    uint8_t packet3[385];
    packet3[0] = 2; // header chỉ gói 3
    memcpy(&packet3[1], ecg_buf + 384*2, 384);

    uint8_t packet4[385];
    packet4[0] = 3; // header chỉ gói 4
    memcpy(&packet4[1], ecg_buf + 384*3, 384);


    // PACKET 1  chunk 1

    tBleStatus ret = aci_gatt_update_char_value_ext(
        Connection_Handle,
        Patientmonitor_Service_Handle,
        ECG_Char_Handle,
        0,              // notify enabled
        389,            // tổng chiều dài
        0,              // offset
        243,            // chunk đầu tiên (MTU limit)
        packet1
    );
    if (ret != BLE_STATUS_SUCCESS) {
         // log lỗi hoặc retry
         printf("Send packet 1 failed, Error code: 0x%02X\n", ret);

    }else{
    	printf("Send CHUNK 1 packet 1: OK\n");
    }
    // PACKET 1  chunk 2
    ret = aci_gatt_update_char_value_ext(
            Connection_Handle,
            Patientmonitor_Service_Handle,
            ECG_Char_Handle,
            1,              // notify enabled
            389,            // tổng chiều dài
            243,              // offset
            389-243,            // chunk đầu tiên (MTU limit)
            packet1+243
        );
    if (ret != BLE_STATUS_SUCCESS) {
         // log lỗi hoặc retry
        printf("Send CHUNK 1 packet 1 failed, Error code: 0x%02X\n", ret);
    }else{
    	printf("Send CHUNK 2 packet 1: OK\n");
    }



    // PACKET 2  chunk 1

    ret = aci_gatt_update_char_value_ext(
            Connection_Handle,
            Patientmonitor_Service_Handle,
            ECG_Char_Handle,
            0,              // notify enabled
            385,            // tổng chiều dài
            0,              // offset
            243,            // chunk đầu tiên (MTU limit)
            packet2
        );
        if (ret != BLE_STATUS_SUCCESS) {
             // log lỗi hoặc retry
             printf("Send CHUNK 1 packet 2 failed, Error code: 0x%02X\n", ret);

        }else{
        	printf("Send CHUNK 1 packet 2: OK\n");
        }

        // PACKET 2  chunk 2

     ret = aci_gatt_update_char_value_ext(
                Connection_Handle,
                Patientmonitor_Service_Handle,
                ECG_Char_Handle,
                1,              // notify enabled
                385,            // tổng chiều dài
                243,              // offset
                385-243,            // chunk đầu tiên (MTU limit)
                packet2+243
            );
        if (ret != BLE_STATUS_SUCCESS) {
             // log lỗi hoặc retry
            printf("Send CHUNK 2 packet 2 failed, Error code: 0x%02X\n", ret);
        }else{
        	printf("Send CHUNK 2 packet 2: OK\n");
        }

     // PACKET 3  chunk 1
        ret = aci_gatt_update_char_value_ext(
                Connection_Handle,
                Patientmonitor_Service_Handle,
                ECG_Char_Handle,
                0,              // notify enabled
                385,            // tổng chiều dài
                0,              // offset
                243,            // chunk đầu tiên (MTU limit)
                packet3
            );
            if (ret != BLE_STATUS_SUCCESS) {
                 // log lỗi hoặc retry
                 printf("Send CHUNK 1 packet 3 failed, Error code: 0x%02X\n", ret);

            }else{
            	printf("Send CHUNK 1 packet 3: OK\n");
            }
            // PACKET 3  chunk 2
            ret = aci_gatt_update_char_value_ext(
                            Connection_Handle,
                            Patientmonitor_Service_Handle,
                            ECG_Char_Handle,
                            1,              // notify enabled
                            385,            // tổng chiều dài
                            243,              // offset
                            385-243,            // chunk đầu tiên (MTU limit)
                            packet3+243
                        );
                    if (ret != BLE_STATUS_SUCCESS) {
                         // log lỗi hoặc retry
                        printf("Send CHUNK 2 packet 3 failed, Error code: 0x%02X\n", ret);
                    }else{
                    	printf("Send CHUNK 2 packet 3: OK\n");
                    }




                    // PACKET 4  chunk 1
                           ret = aci_gatt_update_char_value_ext(
                                   Connection_Handle,
                                   Patientmonitor_Service_Handle,
                                   ECG_Char_Handle,
                                   0,              // notify enabled
                                   385,            // tổng chiều dài
                                   0,              // offset
                                   243,            // chunk đầu tiên (MTU limit)
                                   packet4
                               );
                               if (ret != BLE_STATUS_SUCCESS) {
                                    // log lỗi hoặc retry
                                    printf("Send CHUNK 1 packet 4 failed, Error code: 0x%02X\n", ret);

                               }else{
                               	printf("Send CHUNK 1 packet 4: OK\n");
                               }
                               // PACKET 3  chunk 2
                               ret = aci_gatt_update_char_value_ext(
                                               Connection_Handle,
                                               Patientmonitor_Service_Handle,
                                               ECG_Char_Handle,
                                               1,              // notify enabled
                                               385,            // tổng chiều dài
                                               243,              // offset
                                               385-243,            // chunk đầu tiên (MTU limit)
                                               packet4+243
                                           );
                                       if (ret != BLE_STATUS_SUCCESS) {
                                            // log lỗi hoặc retry
                                           printf("Send CHUNK 2 packet 4 failed, Error code: 0x%02X\n", ret);
                                       }else{
                                       	printf("Send CHUNK 2 packet 4: OK\n");
                                       }
}





