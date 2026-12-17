/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#ifndef SLIMENRF_SYSTEM_POWER
#define SLIMENRF_SYSTEM_POWER

void sys_interface_suspend(void);
void sys_interface_resume(void);

void sys_interface_dev_suspend(const struct device *dev);
void sys_interface_dev_resume(const struct device *dev);

void sys_request_WOM(bool force, bool immediate);
void sys_request_system_off(bool immediate);
void sys_request_system_reboot(bool immediate);
void sys_request_system_silent_off(bool immediate);
void sys_request_system_dfu_uf2(bool immediate);
void sys_request_system_dfu_serial(bool immediate);

bool vin_read(void);

enum power_state_request {
	POWER_REQUEST_CLEAR = -1,
	POWER_REQUEST_NORMAL = 0,
	POWER_REQUEST_WOM = 1,
	POWER_REQUEST_WOM_FORCE = 2,
	POWER_REQUEST_OFF = 3,
	POWER_REQUEST_REBOOT = 4,
	POWER_REQUEST_OFF_SILENT = 5,
	POWER_REQUEST_UF2 = 6,
	POWER_REQUEST_UF2_SERIAL = 7
};

#endif