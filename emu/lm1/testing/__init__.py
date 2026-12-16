# SPDX-FileCopyrightText: 2026 Daniel Goldman
# SPDX-License-Identifier: Apache-2.0
"""LM-1 test harness.

Threaded test runner with per-test status tracking, PID file,
and result store in /tmp.  Designed to be driven by the Makefile.
"""
