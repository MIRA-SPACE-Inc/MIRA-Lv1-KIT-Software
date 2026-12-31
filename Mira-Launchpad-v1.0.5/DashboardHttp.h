#pragma once

class WebServer;

void attachDashboardRoutes(WebServer& server);
bool authorizeApi(WebServer& server);
bool authorizeDashboard(WebServer& server);
