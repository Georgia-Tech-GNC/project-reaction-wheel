#include "testing_interface_commands.hpp"
#include "unordered_map"

void listCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    const char* helpText =
        "Available commands:\n"
        " - list - lists available commands\n"
        " - pid get - gets the current PID controller settings\n"
        " - pid set [kp=<value>] [ki=<value>] [kd=<value>] [min_out=<value>] [max_out=<value>] - sets the PID controller settings\n"
        "\t (omit any values you don't want to set)\n"
        " - pid clear - resets the PID controller settings to default\n"
        " - state - gets the current state of the rocket\n";
    std::printf(helpText);
}

void stateCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    std::printf("STATE command executed with %zu arguments.\n", args.size() - 1);
}

static void pidGetCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    std::printf("PID GET command executed.\n");

    if (args.empty()) {
        std::printf("No PID settings specified.\n");
        return;
    }

    for (const auto& arg : args) {
        std::printf("Requested PID setting: %s\n", arg.c_str());

        // Split around =
        auto delimiterPos = arg.find('=');
        if (delimiterPos != std::string::npos) {
            auto key = arg.substr(0, delimiterPos);
            auto value = arg.substr(delimiterPos + 1);
            std::printf("Key: %s, Value: %s\n", key.c_str(), value.c_str());
        } else {
            std::printf("Key: %s, Value: (not specified)\n", arg.c_str());
        }
    }
}

static void pidSetCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    std::printf("PID SET command executed with %zu arguments.\n", args.size() - 1);
}

static void pidClearCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    std::printf("PID CLEAR command executed.\n");
}

static const std::unordered_map<std::string, CommandFunction> pidSubcommandMap = {
  {"get", pidGetCommand},
  {"set", pidSetCommand},
  {"clear", pidClearCommand}
};

void pidCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
  std::printf("PID command executed with %zu arguments.\n", args.size() - 1);

  if (args.empty()) {
      std::printf("No subcommand provided for PID.\n");
      return;
  }

  auto subcommand = args[0];
  auto it = pidSubcommandMap.find(subcommand);
  if (it != pidSubcommandMap.end()) {
      CommandFunction command = it->second;

      // Remove the subcommand from args to leave only arguments
      args.erase(args.begin());

      command(args, ctx);
  } else {
      std::printf("Unknown PID subcommand: %s\n", subcommand.c_str());
  }
}