# SPDX-FileCopyrightText: © 2026 Krishang Talsania
# SPDX-License-Identifier: Apache-2.0
import os
import sys

SW = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if SW not in sys.path:
    sys.path.insert(0, SW)
