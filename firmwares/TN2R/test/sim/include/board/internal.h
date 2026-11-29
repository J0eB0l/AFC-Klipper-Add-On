#include <stdint.h>
struct sim_rcc { volatile uint32_t CSR; };
extern struct sim_rcc sim_rcc;
#define RCC (&sim_rcc)
#define RCC_CSR_LPWRRSTF (1u<<31)
#define RCC_CSR_WWDGRSTF (1u<<30)
#define RCC_CSR_IWDGRSTF (1u<<29)
#define RCC_CSR_SFTRSTF (1u<<28)
#define RCC_CSR_PORRSTF (1u<<27)
#define RCC_CSR_PINRSTF (1u<<26)
#define RCC_CSR_RMVF (1u<<24)
void NVIC_SystemReset(void);
extern uint32_t sim_uid[3];
#define TN2R_UID_ADDR (sim_uid)
extern int sim_usb_detached;
#define TN2R_USB_DETACH() (sim_usb_detached = 1)
