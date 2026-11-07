/* Entry point for the HIL firmware image. startup.c calls main(); the HIL
 * loop lives in hil_target.cpp and never returns. */
extern int hil_main(void);
int main(void) { return hil_main(); }
