// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

//! Generate a reusable parser for the records in the STEP DATA section.

use arbeto::{Grammar, codegen};
use std::{env, fs, path::PathBuf};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    println!("cargo::rerun-if-changed=src/part21.arbeto");
    let grammar = Grammar::compile(include_str!("src/part21.arbeto"))?;
    let dir = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    // The index stores the definition ID and each semantic value. Skip
    // the structural wrappers and the keyword already covered by "typed".
    let parser = codegen::parser_with_reductions(&grammar, "record", |rule| {
        !matches!(rule, "record" | "arguments" | "value" | "keyword")
    })?;
    fs::write(dir.join("record.rs"), parser)?;
    Ok(())
}
