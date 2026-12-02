# Licensed under the Apache-2.0 license
# SPDX-License-Identifier: Apache-2.0

"""AST1040 SSMCU test platform and explicit PAC selection."""

TARGET_COMPATIBLE_WITH = ["//target/veer/ast1040:ssmcu"]

def _pac_required_impl(_ctx):
    fail("Select the SSMCU-address PAC with --//target/veer/ast1040:pac=<PAC rust_library label>. The CM4 PAC must not be used for this image.")

pac_required = rule(implementation = _pac_required_impl)
