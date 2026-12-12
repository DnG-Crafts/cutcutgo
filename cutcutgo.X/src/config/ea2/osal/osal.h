/* Explore Air 2: no RTOS, and Grbl's serial buffers are only touched from the main loop. */
#ifndef EA2_OSAL_H
#define EA2_OSAL_H
#define OSAL_MUTEX_HANDLE_TYPE        unsigned char
#define OSAL_RESULT_TRUE              1
#define OSAL_WAIT_FOREVER             0xFFFFu
#define OSAL_MUTEX_Create(m)          ((void)(m))
#define OSAL_MUTEX_Lock(m, t)         ((void)(m), (void)(t), OSAL_RESULT_TRUE)
#define OSAL_MUTEX_Unlock(m)          ((void)(m))
#endif
