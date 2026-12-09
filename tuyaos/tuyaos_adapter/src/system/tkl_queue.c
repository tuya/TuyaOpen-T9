/**
 * @file tkl_queue.c
 * @brief the default weak implements of tuya os queue, this implement only used when OS=linux
 * @version 0.1
 * @date 2019-08-15
 *
 * @copyright Copyright 2020-2021 Tuya Inc. All Rights Reserved.
 *
 */

#include "tkl_queue.h"
#include "tkl_system.h"
#include "tkl_memory.h"
#include "tkl_output.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#if defined(ENABLE_EXT_RAM) && (ENABLE_EXT_RAM == 1)
#include <stdbool.h>
/* The heap manager owns the PSRAM range check; only the predicate is needed
 * here, so declare it locally instead of pulling in the private heap header
 * (same pattern as t9_os/ap/components/bk_cli/shell_mailbox_cp1.c). */
extern bool ptr_is_psram_heap(void *ptr);
#endif

typedef struct {
    xQueueHandle queue;
} QUEUE_MANAGE, *P_QUEUE_MANAGE;

/**
 * @brief Create message queue
 *
 * @param[in] msgsize message size
 * @param[in] msgcount message number
 * @param[out] queue the queue handle created
 *
 * @return OPRT_OK on success. Others on error, please refer to tuya_error_code.h
 */
OPERATE_RET tkl_queue_create_init(TKL_QUEUE_HANDLE *queue, INT_T msgsize, INT_T msgcount)
{
    if (!queue) {
        return OPRT_OS_ADAPTER_INVALID_PARM;
    }

    *queue = NULL;

    *queue = (TKL_QUEUE_HANDLE)xQueueCreate(msgcount, msgsize);
    if (*queue == NULL) {
        return OPRT_OS_ADAPTER_QUEUE_CREAT_FAILED;
    }

    return OPRT_OK;
}

/**
 * @brief Create a message queue whose control block and storage live in PSRAM
 *
 * The queue is a FreeRTOS static queue, so the kernel does not allocate from
 * its own heap. One PSRAM block holds:
 *
 *   [original allocation pointer][padding][StaticQueue_t][padding][storage]
 *
 * xQueueCreateStatic() returns the StaticQueue_t pointer as the queue handle,
 * so the aligned block base is the handle. The original allocator pointer is
 * stored immediately before it; tkl_queue_free() uses that to release the
 * whole block after vQueueDelete().
 *
 * @param[in] msgsize message size
 * @param[in] msgcount message number
 * @param[out] queue the queue handle created
 *
 * @return OPRT_OK on success. Others on error, please refer to tuya_error_code.h
 */
OPERATE_RET tkl_queue_create_init_in_psram(TKL_QUEUE_HANDLE *queue, INT_T msgsize, INT_T msgcount)
{
    if (!queue || msgsize <= 0 || msgcount <= 0) {
        return OPRT_OS_ADAPTER_INVALID_PARM;
    }

    *queue = NULL;

    const size_t align        = (size_t)portBYTE_ALIGNMENT;
    const size_t msg_bytes    = (size_t)msgsize;
    const size_t msg_num      = (size_t)msgcount;

    if (msg_bytes > (size_t)-1 / msg_num) {
        return OPRT_OS_ADAPTER_INVALID_PARM;
    }

    const size_t storage_size = msg_bytes * msg_num;
    /* Worst case: align the queue base after the saved pointer, then align the
     * storage after the StaticQueue_t. */
    const size_t total        = sizeof(void *) + align - 1 +
                                sizeof(StaticQueue_t) + align - 1 + storage_size;

    void *raw = tkl_system_psram_malloc(total);
    if (raw == NULL) {
        return OPRT_OS_ADAPTER_QUEUE_CREAT_FAILED;
    }

    uint8_t *base = (uint8_t *)(((uintptr_t)raw + sizeof(void *) + align - 1) &
                                ~((uintptr_t)align - 1));
    ((void **)base)[-1] = raw;

    uint8_t *storage = (uint8_t *)(((uintptr_t)base + sizeof(StaticQueue_t) + align - 1) &
                                   ~((uintptr_t)align - 1));

    QueueHandle_t handle = xQueueCreateStatic((UBaseType_t)msgcount,
                                              (UBaseType_t)msgsize,
                                              storage,
                                              (StaticQueue_t *)base);
    if (handle == NULL) {
        tkl_system_psram_free(raw);
        return OPRT_OS_ADAPTER_QUEUE_CREAT_FAILED;
    }

    *queue = (TKL_QUEUE_HANDLE)handle;
    return OPRT_OK;
}

/**
 * @brief post a message to the message queue
 *
 * @param[in] queue the handle of the queue
 * @param[in] data the data of the message
 * @param[in] timeout timeout time
 *
 * @return OPRT_OK on success. Others on error, please refer to tuya_error_code.h
 */
OPERATE_RET tkl_queue_post(CONST TKL_QUEUE_HANDLE queue, VOID_T *data, UINT_T timeout)
{
    int ret = pdPASS;

    if (!queue) {
        return OPRT_OS_ADAPTER_INVALID_PARM;
    }

extern uint32_t platform_is_in_interrupt_context( void );
    if (platform_is_in_interrupt_context() == 0) {
        if (timeout == TKL_QUEUE_WAIT_FOREVER) {
            ret = xQueueSend(queue, data, portMAX_DELAY);
        } else {
            UINT_T ticks = timeout / portTICK_RATE_MS;

            if (ticks == 0) {
                ticks = 1;
            }
            ret = xQueueSend(queue, data, ticks);
        }
    } else {
        signed portBASE_TYPE xHigherPriorityTaskWoken = pdFALSE;
        ret = xQueueSendFromISR(queue, data, &xHigherPriorityTaskWoken);
        portEND_SWITCHING_ISR(xHigherPriorityTaskWoken);
    }

    if (pdPASS != ret) {
        return OPRT_OS_ADAPTER_QUEUE_SEND_FAIL;
    }

    return OPRT_OK;
}

/**
 * @brief fetch message from the message queue
 *
 * @param[in] queue the message queue handle
 * @param[inout] msg the message fetch form the message queue
 * @param[in] timeout timeout time
 *
 * @return OPRT_OK on success. Others on error, please refer to tuya_error_code.h
 */
OPERATE_RET tkl_queue_fetch(CONST TKL_QUEUE_HANDLE queue, VOID_T *msg, UINT_T timeout)
{
    void *dummyptr;
    int ret = pdPASS;

    if (!queue) {
        return OPRT_OS_ADAPTER_INVALID_PARM;
    }

    if (msg == NULL) {
        msg = &dummyptr;
    }

    if (timeout == TKL_QUEUE_WAIT_FOREVER) {
        ret = xQueueReceive(queue, msg, portMAX_DELAY);
    } else {
        UINT_T ticks = timeout / portTICK_RATE_MS;

        if (ticks == 0) {
            ticks = 1;
        }
        ret = xQueueReceive(queue, msg, ticks);
    }

    if (pdPASS != ret) {
        return OPRT_OS_ADAPTER_QUEUE_SEND_FAIL;
    }

    return OPRT_OK;
}


/**
 * @brief free the message queue
 *
 * @param[in] queue the message queue handle
 *
 * @return VOID_T
 */
VOID_T tkl_queue_free(CONST TKL_QUEUE_HANDLE queue)
{
    if (!queue) {
        return ;
    }

    if (uxQueueMessagesWaiting((QueueHandle_t)queue)) {
        /* Line for breakpoint.  Should never break here! */
        portNOP();
        // TODO notify the user of failure.
    }

    vQueueDelete((QueueHandle_t)queue);

#if defined(ENABLE_EXT_RAM) && (ENABLE_EXT_RAM == 1)
    /* Static PSRAM queues: vQueueDelete() only releases dynamically allocated
     * queues, so release the single PSRAM block here. Dynamic queues come from
     * the SRAM/FreeRTOS heap and are skipped by the range check. */
    if (ptr_is_psram_heap((void *)queue)) {
        void *raw = ((void **)queue)[-1];
        if (raw != NULL) {
            tkl_system_psram_free(raw);
        }
    }
#endif
}
