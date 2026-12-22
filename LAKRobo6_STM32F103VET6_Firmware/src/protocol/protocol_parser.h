#ifndef LAKROBO6_PROTOCOL_PARSER_H
#define LAKROBO6_PROTOCOL_PARSER_H

#include <Arduino.h>

void protocolInit();
void protocolUpdate(Print &out);
void protocolPollSerial(Stream &io);
void protocolHandleLine(char *line, Print &out);
void protocolReportStatus(Print &out);
void protocolReportInfo(Print &out);

#endif // LAKROBO6_PROTOCOL_PARSER_H
