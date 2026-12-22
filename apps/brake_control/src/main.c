#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

int main(void)
{
    printk("Zephyr application started.\n");
    while (1) {
        k_sleep(K_SECONDS(1));
    }
    return 0;
}
