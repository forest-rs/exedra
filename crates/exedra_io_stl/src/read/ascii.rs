// Copyright 2026 the Exedra Authors
// SPDX-License-Identifier: Apache-2.0 OR MIT

use super::{Facet, ReadError, ReadProblem, file};

pub(super) fn line<'a>(rest: &mut &'a [u8]) -> &'a [u8] {
    let len = rest
        .iter()
        .position(|b| matches!(*b, b'\n' | b'\r'))
        .unwrap_or(rest.len());
    let (line, tail) = rest.split_at(len);
    *rest = tail;
    line
}
pub(super) fn name(bytes: &[u8]) -> Option<&str> {
    let bytes = bytes.trim_ascii();
    bytes
        .iter()
        .all(|b| b.is_ascii_graphic() || *b == b' ')
        .then(|| core::str::from_utf8(bytes).unwrap())
}

pub(super) fn next(
    rest: &mut &[u8],
    end: usize,
    index: usize,
    max_facets: usize,
    expected_name: &str,
) -> Result<Option<Facet>, ReadError> {
    let (token, offset) = word(rest, end);
    if token == b"endsolid" {
        if !matches!(name(line(rest)),Some(n) if n.is_empty() || n==expected_name) {
            return Err(file(offset, ReadProblem::Expected("matching solid name")));
        }
        let trailing = rest.trim_ascii_start();
        if !trailing.is_empty() {
            return Err(file(
                end - trailing.len(),
                ReadProblem::Expected("end of input"),
            ));
        }
        return Ok(None);
    }
    let error = |offset, problem| ReadError {
        offset,
        facet: Some(index),
        problem,
    };
    if token != b"facet" {
        return Err(error(offset, ReadProblem::Expected("facet or endsolid")));
    }
    if index >= max_facets {
        return Err(error(offset, ReadProblem::FacetLimit));
    }
    let expect = |rest: &mut &[u8], expected: &'static str| {
        let (token, offset) = word(rest, end);
        if token != expected.as_bytes() {
            return Err(error(offset, ReadProblem::Expected(expected)));
        }
        Ok(())
    };
    let vector = |rest: &mut &[u8]| {
        let mut v = [0.; 3];
        for value in &mut v {
            let (token, offset) = word(rest, end);
            *value = core::str::from_utf8(token)
                .ok()
                .and_then(|text| text.parse::<f32>().ok())
                .ok_or_else(|| error(offset, ReadProblem::Expected("number")))?;
            if !value.is_finite() {
                return Err(error(offset, ReadProblem::NonFinite));
            }
        }
        Ok(v)
    };
    expect(rest, "normal")?;
    let normal = vector(rest)?;
    expect(rest, "outer")?;
    expect(rest, "loop")?;
    let mut vertices = [[0.; 3]; 3];
    for vertex in &mut vertices {
        expect(rest, "vertex")?;
        *vertex = vector(rest)?;
    }
    expect(rest, "endloop")?;
    expect(rest, "endfacet")?;
    Ok(Some(Facet {
        normal,
        vertices,
        attribute: 0,
    }))
}

fn word<'a>(rest: &mut &'a [u8], end: usize) -> (&'a [u8], usize) {
    let input = rest.trim_ascii_start();
    let len = input
        .iter()
        .position(u8::is_ascii_whitespace)
        .unwrap_or(input.len());
    let (token, tail) = input.split_at(len);
    *rest = tail;
    (token, end - input.len())
}
