// SPDX-License-Identifier: GPL-2.0
/* Optional Android userspace test. See README.rst for the runtime libraries. */
#include <dlfcn.h>
#include <stdio.h>

int main(int argc, char **argv)
{
	int (*run)(int count, char **args);
	void *lib;
	int ret;

	setbuf(stdout, NULL);
	lib = dlopen("libmdla_ut.so", RTLD_NOW);
	if (!lib) {
		fprintf(stderr, "Cannot load the MDLA test library (%s)\n", dlerror());
		return 2;
	}
	run = dlsym(lib, "execute_pattern");
	if (!run) {
		fprintf(stderr, "Cannot find execute_pattern (%s)\n", dlerror());
		return 2;
	}
	ret = run(argc, argv);
	printf("execute_pattern returned %d\n", ret);
	return ret;
}
