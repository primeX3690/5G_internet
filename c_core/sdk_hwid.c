/* Send this tool to a customer: it prints the hardware ID you need to issue their licence. */
#include <stdio.h>
#include "license.h"
int main(void) {
    char id[65];
    int rc = ntn_hwid(id);
    if (rc) { fprintf(stderr, "%s\n", ntn_license_strerror(rc)); return 1; }
    puts(id);
    return 0;
}
