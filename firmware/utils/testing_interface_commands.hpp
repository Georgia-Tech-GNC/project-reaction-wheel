#pragma once
#include <vector>
#include <string>
#include "uart_console_ctx.hpp"

typedef void (*PrintFunction)(const char* format, ...);
typedef void (*CommandFunction)(std::vector<std::string>&, UartConsoleCtx&, PrintFunction);

void listCommand(std::vector<std::string>& args, UartConsoleCtx& ctx, PrintFunction printFunc);
void pidCommand(std::vector<std::string>& args, UartConsoleCtx& ctx, PrintFunction printFunc);
void stateCommand(std::vector<std::string>& args, UartConsoleCtx& ctx, PrintFunction printFunc);