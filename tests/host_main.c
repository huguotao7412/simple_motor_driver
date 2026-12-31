/* Host entry. The scenario tests expect one fresh process per case. */
#include <stdlib.h>
extern volatile unsigned scenario;
int scenario_main(void);
int main(int argc, char **argv)
{
    scenario = argc > 1 ? (unsigned)atoi(argv[1]) : 0;
    return scenario_main();
}
