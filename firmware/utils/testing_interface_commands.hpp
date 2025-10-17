#pragma once
#include <vector>
#include <string>

typedef void (*CommandFunction)(std::vector<std::string>&);

void listCommand(std::vector<std::string>& args);
void pidCommand(std::vector<std::string>& args);
void stateCommand(std::vector<std::string>& args);