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
    const char* msg = "Rocket State:\n"
                      " (Rocket state details would be printed here)\n";
    std::printf(msg);
}

static void pidGetCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    const char* msg = "Current PID settings:\n"
                      " - kp: %f\n"
                      " - ki: %f\n"
                      " - kd: %f\n"
                      " - min_output: %f\n"
                      " - max_output: %f\n"
                      " - integral: %f\n"
                      " - last_error: %f\n";

    std::printf(msg,
        ctx.pid->kp,
        ctx.pid->ki,
        ctx.pid->kd,
        ctx.pid->min_output,
        ctx.pid->max_output,
        ctx.pid->integral,
        ctx.pid->last_error
    );
}

static void pidSetCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    std::printf("PID SET command executed with %zu arguments.\n", args.size() - 1);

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

            // Update the PID settings
            float oldVal, newVal;
            float* targetPtr = nullptr;
            if (key == "kp") {
                targetPtr = &ctx.pid->kp;
            } else if (key == "ki") {
                targetPtr = &ctx.pid->ki;
            } else if (key == "kd") {
                targetPtr = &ctx.pid->kd;
            } else if (key == "min_out") {
                targetPtr = &ctx.pid->min_output;
            } else if (key == "max_out") {
                targetPtr = &ctx.pid->max_output;
            } else {
                std::printf("Unknown PID parameter: %s\n", key.c_str());
                continue;
            }

            try {
                newVal = std::stof(value);
                oldVal = *targetPtr;
                *targetPtr = newVal;
                std::printf("Updated %s: %f -> %f\n", key.c_str(), oldVal, newVal);
            } catch (const std::invalid_argument&) {
                std::printf("Invalid value for %s: %s\n", key.c_str(), value.c_str());
            }
        } else {
            std::printf("Key: %s, Value: (not specified)\n", arg.c_str());
        }
    }
}

static void pidClearCommand(std::vector<std::string>& args, UartConsoleCtx& ctx) {
    const char* msg = "PID cleared:\n"
                      " - kp: %f -> %f\n"
                      " - ki: %f -> %f\n"
                      " - kd: %f -> %f\n"
                      " - min_output: %f -> %f\n"
                      " - max_output: %f -> %f\n"
                      " - integral: %f -> %f\n"
                      " - last_error: %f -> %f\n";

    std::printf(msg,
        ctx.pid->kp, PID_DEFAULTS.kp,
        ctx.pid->ki, PID_DEFAULTS.ki,
        ctx.pid->kd, PID_DEFAULTS.kd,
        ctx.pid->min_output, PID_DEFAULTS.min_output,
        ctx.pid->max_output, PID_DEFAULTS.max_output,
        ctx.pid->integral, PID_DEFAULTS.integral,
        ctx.pid->last_error, PID_DEFAULTS.last_error
    );

    ctx.pid->kp = PID_DEFAULTS.kp;
    ctx.pid->ki = PID_DEFAULTS.ki;
    ctx.pid->kd = PID_DEFAULTS.kd;
    ctx.pid->min_output = PID_DEFAULTS.min_output;
    ctx.pid->max_output = PID_DEFAULTS.max_output;
    ctx.pid->integral = PID_DEFAULTS.integral;
    ctx.pid->last_error = PID_DEFAULTS.last_error;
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