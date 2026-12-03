# Licensed under the Apache-2.0 license
# SPDX-License-Identifier: Apache-2.0

"""Build the shared MCTP test protocol against a platform's HCI driver."""

load("@rules_rust//rust:defs.bzl", "rust_library")

def mctp_protocol(name, driver, target_compatible_with):
    rust_library(
        name = name,
        srcs = [
            Label("//target/common/i3c_hci/mctp:lib.rs"),
            Label("//target/common/i3c_hci/mctp:controller.rs"),
            Label("//target/common/i3c_hci/mctp:target.rs"),
        ],
        crate_root = Label("//target/common/i3c_hci/mctp:lib.rs"),
        crate_name = "hci_mctp_test",
        aliases = {driver: "i3c_hci"},
        edition = "2024",
        # Keep the tight PIO drain loop optimized in fastbuild images too.
        rustc_flags = ["-Copt-level=s"],
        target_compatible_with = target_compatible_with,
        deps = [driver],
    )
