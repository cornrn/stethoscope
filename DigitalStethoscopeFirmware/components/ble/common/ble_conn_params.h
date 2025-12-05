/**
 * Copyright (c) 2012 - 2018, Nordic Semiconductor ASA
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form, except as embedded into a Nordic
 *    Semiconductor ASA integrated circuit in a product or a software update for
 *    such product, must reproduce the above copyright notice, this list of
 *    conditions and the following disclaimer in the documentation and/or other
 *    materials provided with the distribution.
 *
 * 3. Neither the name of Nordic Semiconductor ASA nor the names of its
 *    contributors may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * 4. This software, with or without modification, must only be used with a
 *    Nordic Semiconductor ASA integrated circuit.
 *
 * 5. Any software provided in binary form under this license must not be reverse
 *    engineered, decompiled, modified and/or disassembled.
 *
 * THIS SOFTWARE IS PROVIDED BY NORDIC SEMICONDUCTOR ASA "AS IS" AND ANY EXPRESS
 * OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES
 * OF MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL NORDIC SEMICONDUCTOR ASA OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE
 * GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */
/** @file
 *
 * @defgroup ble_conn_params Connection Parameters Negotiation
 * @{
 * @ingroup ble_sdk_lib
 * @brief Module for initiating and executing a connection parameters negotiation procedure.
 */

#ifndef BLE_CONN_PARAMS_H__
#define BLE_CONN_PARAMS_H__

#include <stdint.h>
#include "ble.h"
#include "ble_srv_common.h"
#include "sdk_errors.h"

#ifdef __cplusplus
extern "C" {
#endif

//连接参数协商模块事件类型
typedef enum
{
    BLE_CONN_PARAMS_EVT_FAILED,                 //协商失败
    BLE_CONN_PARAMS_EVT_SUCCEEDED               //协商成功
} ble_conn_params_evt_type_t;

/**@brief Connection Parameters Module event. */
typedef struct
{
    ble_conn_params_evt_type_t evt_type;                            //!< Type of event.
    uint16_t                   conn_handle;                         //!< Connection the event refers to.
} ble_conn_params_evt_t;

/**@brief Connection Parameters Module event handler type. */
typedef void (*ble_conn_params_evt_handler_t) (ble_conn_params_evt_t * p_evt);


//连接参数模块初始化结构体，包含初始化连接参数协商模块所需的所有选项和数据
typedef struct
{
  //指向应用程序中设置的连接参数，如果p_conn_params在初始化函数conn_params_init()中设置为NULL，那么连接参数将从主机获取
	ble_gap_conn_params_t *       p_conn_params;                   
	//连接或启动通知到首次发起连接参数更新请求之间的时间（单位是定时器时钟滴答数量）
  uint32_t                      first_conn_params_update_delay;   
  //每次调用sd_ble_gap_conn_param_update()函数发起连接参数更新请求的之间的间隔时间（单位是定时器时钟滴答数量），4.0BLE规格中建议值是30秒
	uint32_t                      next_conn_params_update_delay;    
  //放弃连接参数协商前尝试连接参数协商的最大次数
	uint8_t                       max_conn_params_update_count;     
  //设置连接参数更新从通知使能或连接事件开始计时。
  //如果从通知使能开始计时，设置为对应CCCD(客户端特性配置描述符)句柄，
  //如果时从连接事件开始计时，设置为BLE_GATT_HANDLE_INVALID
	uint16_t                      start_on_notify_cccd_handle;      
  //设置为true时，如果连接参数更新失败，则自动断开连接。设置为false则不会断开连接
	bool                          disconnect_on_fail;               
  //事件处理函数句柄，处理连接参数协商事件
	ble_conn_params_evt_handler_t evt_handler;                      
  //错误处理函数句柄，发生错误时调用
	ble_srv_error_handler_t       error_handler;                    
} ble_conn_params_init_t;


/**@brief Function for initializing the Connection Parameters module.
 *
 * @note If the negotiation procedure should be triggered when notification/indication of
 *       any characteristic is enabled by the peer, then this function must be called after
 *       having initialized the services.
 *
 * @param[in]   p_init  This contains information needed to initialize this module.
 *
 * @retval      NRF_SUCCESS              Successful initialization.
 * @retval      NRF_ERROR_INVALID_ADDR   The provided Connection Parameters pointer is invalid.
 * @retval      NRF_ERROR_INVALID_PARAM  The provided Connection Parameters are not valid.
 * @retval      NRF_ERROR_NULL           @p p_init was NULL.
 * @retval      NRF_ERROR_INTERNAL       An unexpected error occurred.
 */
ret_code_t ble_conn_params_init(const ble_conn_params_init_t * p_init);

/**@brief Function for stopping the Connection Parameters module.
 *
 * @details This function is intended to be used by the application to clean up the connection
 *          parameters update module. This will stop the connection parameters update timer if
 *          running, thereby preventing any impending connection parameters update procedure. This
 *          function must be called by the application when it needs to clean itself up (for
 *          example, before disabling the bluetooth SoftDevice) so that an unwanted timer expiry
 *          event can be avoided.
 *
 * @retval      NRF_SUCCESS         Successfully stopped module.
 * @retval      NRF_ERROR_BUSY      Could not complete operation at this time. Try again later.
                                    Note that some timers may have been disabled.
 * @retval      NRF_ERROR_INTERNAL  An unexpected error occurred.
 */
ret_code_t ble_conn_params_stop(void);

/**@brief Function for changing the current connection parameters to a new set.
 *
 *  @details Use this function to change the connection parameters to a new set of parameter
 *       (ie different from the ones given at init of the module).
 *       This function is useful for scenario where most of the time the application
 *       needs a relatively big connection interval, and just sometimes, for a temporary
 *       period requires shorter connection interval, for example to transfer a higher
 *       amount of data.
 *       If the given parameters does not match the current connection's parameters
 *       this function initiates a new negotiation.
 *
 * @param[in]  conn_handle   The connection to change connection parameters on.
 * @param[in]  p_new_params  This contains the new connections parameters to setup.
 *
 * @retval NRF_SUCCESS                    Successfully started Connection Parameter update procedure.
 * @retval NRF_ERROR_INVALID_ADDR         The provided Connection Parameters pointer is invalid.
 * @retval NRF_ERROR_INVALID_PARAM        The provided Connection Parameters are not valid.
 * @retval BLE_ERROR_INVALID_CONN_HANDLE  The provided connection handle is invalid.
 * @retval NRF_ERROR_INVALID_STATE        The connection is not in a state where this operation can
 *                                        performed.
 * @retval NRF_ERROR_BUSY                 Could not start operation at this time. Try again later.
 * @retval NRF_ERROR_NO_MEM               The SoftDevice lacks the memory to perform the action.
 */
ret_code_t ble_conn_params_change_conn_params(uint16_t                conn_handle,
                                              ble_gap_conn_params_t * p_new_params);

#ifdef __cplusplus
}
#endif

#endif // BLE_CONN_PARAMS_H__

/** @} */
