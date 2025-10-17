#include "testing_interface.hpp"
#include <unordered_map>
#include <vector>

void tokenize(const char* command, int length, std::vector<std::string>& tokens) {
    std::string currentToken;
    for (int i = 0; i < length; ++i) {
        if (command[i] == ' ' || command[i] == '\n' || command[i] == '\r') {
            if (!currentToken.empty()) {
                tokens.push_back(currentToken);
                currentToken.clear();
            }
        } else {
            currentToken += command[i];
        }
    }
    if (!currentToken.empty()) {
        tokens.push_back(currentToken);
    }
}

void listCommand(std::vector<std::string>& args) {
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

void pidCommand(std::vector<std::string>& args) {
    std::printf("PID command executed with %zu arguments.\n", args.size() - 1);
}

void stateCommand(std::vector<std::string>& args) {
    std::printf("STATE command executed with %zu arguments.\n", args.size() - 1);
}

typedef void (*CommandFunction)(std::vector<std::string>&);

const std::unordered_map<std::string, CommandFunction> commandMap = {
  {"list", listCommand},
  {"pid", pidCommand},
  {"state", stateCommand}
};

void executeCommand(const char* command, int length) {
  std::vector<std::string> tokens;
  tokenize(command, length, tokens);

  if (tokens.empty()) {
    std::printf("No command received.\n");
    return;
  }

  auto commandStr = tokens[0];
  auto it = commandMap.find(commandStr);
  if (it != commandMap.end()) {
    CommandFunction command = it->second;
    command(tokens);
  } else {
    std::printf("Unknown command: %s\n", commandStr.c_str());
  }
}