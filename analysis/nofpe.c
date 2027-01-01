/* Ubuntu's xfoil is built with -ffpe-trap; neutralise the trap set-up only. */
void _gfortran_set_fpe(int x){(void)x;}
int feenableexcept(int x){(void)x;return 0;}
