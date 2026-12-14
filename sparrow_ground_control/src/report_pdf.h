// report_pdf.h - printable PDF report of the plan on screen (see report_pdf.cpp).
#pragma once
#include <QString>
#include "backend.h"

// Writes an A4 PDF describing b.route(): verdict, key numbers, request, map, legs, charts, caveats.
bool writeReportPdf(const QString& path, const Backend& b, QString* err = nullptr);
