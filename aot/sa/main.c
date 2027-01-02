/* Entry point of the command-line program. Left out when the runtime is embedded. */
int sa_cli_main(int argc, char **argv);
int main(int argc, char **argv) { return sa_cli_main(argc, argv); }
