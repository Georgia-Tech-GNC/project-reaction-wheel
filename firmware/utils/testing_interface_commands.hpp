#pragma once
#include <vector>
#include <string>
#include "uart_console_ctx.hpp"

typedef void (*CommandFunction)(std::vector<std::string>&, UartConsoleCtx&);

void listCommand(std::vector<std::string>& args, UartConsoleCtx& ctx);
void pidCommand(std::vector<std::string>& args, UartConsoleCtx& ctx);
void stateCommand(std::vector<std::string>& args, UartConsoleCtx& ctx);