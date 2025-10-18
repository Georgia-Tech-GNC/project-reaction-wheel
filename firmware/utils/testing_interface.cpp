#include "testing_interface.hpp"
#include "testing_interface_commands.hpp"
#include <unordered_map>
#include <cctype>

static void tokenize(const char* command, int length, std::vector<std::string>& tokens) {
  std::string currentToken;

  for (int i = 0; i < length; ++i) {
    if (command[i] == ' ' || command[i] == '\n' || command[i] == '\r') {
      if (command[i] == ' ' && currentToken.empty()) {
        continue; // Skip multiple spaces and leading spaces
      }

      if (!currentToken.empty()) {
        tokens.push_back(currentToken);
        currentToken.clear();
      }
    } else {
      currentToken += std::tolower(command[i]);
    }
  }

  if (!currentToken.empty()) {
    tokens.push_back(currentToken);
  }
}

static const std::unordered_map<std::string, CommandFunction> commandMap = {
  {"list", listCommand},
  {"pid", pidCommand},
  {"state", stateCommand}
};

void executeCommand(const char* command, int length, UartConsoleCtx& ctx, PrintFunction printFunc) {
  std::vector<std::string> tokens;
  tokenize(command, length, tokens);

  if (tokens.empty()) {
    printFunc("No command received.\n");
    return;
  }

  auto commandStr = tokens[0];
  auto it = commandMap.find(commandStr);
  if (it != commandMap.end()) {
    CommandFunction command = it->second;

    // Remove the command from tokens to leave only arguments
    tokens.erase(tokens.begin());

    command(tokens, ctx, printFunc);
  } else {
    printFunc("Unknown command: %s\n", commandStr.c_str());
  }
}