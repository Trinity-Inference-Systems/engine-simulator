//! Parquet logs (plant assembly design, Section 9.2; sensors design, Section 6).
//!
//! A [`ParquetLog`] has a fixed column list. Rows go into column buffers reserved for one
//! row group (65 536 rows); a full group is handed to a writer thread through a bounded
//! channel and its buffers come back for reuse, so appending numeric rows does not
//! allocate after start. Settings are fixed: `DOUBLE` with plain encoding, no
//! dictionary, `ZSTD` level 3, no statistics, a fixed `created_by`, and the run identity
//! and units as key-value metadata, so identical runs give identical files.

#![forbid(unsafe_code)]

use std::fs::File;
use std::path::Path;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::thread::JoinHandle;

use parquet::basic::{
    Compression, Encoding, LogicalType, Repetition, Type as PhysicalType, ZstdLevel,
};
use parquet::column::writer::ColumnWriter;
use parquet::data_type::ByteArray;
use parquet::file::metadata::KeyValue;
use parquet::file::properties::{EnabledStatistics, WriterProperties, WriterVersion};
use parquet::file::writer::SerializedFileWriter;
use parquet::schema::types::Type;

/// Rows per row group.
pub const ROW_GROUP_ROWS: usize = 65_536;

/// The physical type of a column.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ColKind {
    /// DOUBLE.
    F64,
    /// INT64.
    I64,
    /// INT32.
    I32,
    /// BYTE_ARRAY, UTF-8 string.
    Utf8,
    /// BYTE_ARRAY, binary.
    Bytes,
}

/// A column: name, physical type, unit (for the `esim.units` metadata).
#[derive(Clone, Debug, PartialEq)]
pub struct Column {
    /// Name.
    pub name: String,
    /// Type.
    pub kind: ColKind,
    /// Unit.
    pub unit: String,
}

impl Column {
    /// A column.
    #[must_use]
    pub fn new(name: impl Into<String>, kind: ColKind, unit: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            kind,
            unit: unit.into(),
        }
    }
}

/// A value of a mixed row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value<'a> {
    /// DOUBLE.
    F64(f64),
    /// INT64.
    I64(i64),
    /// INT32.
    I32(i32),
    /// String.
    Str(&'a str),
    /// Bytes.
    Bytes(&'a [u8]),
}

/// A log error.
#[derive(Debug)]
pub enum LogError {
    /// File or Parquet error.
    Io(String),
    /// A row does not match the columns.
    Row(String),
}

impl std::fmt::Display for LogError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "log I/O: {e}"),
            Self::Row(e) => write!(f, "log row: {e}"),
        }
    }
}

impl std::error::Error for LogError {}

impl From<parquet::errors::ParquetError> for LogError {
    fn from(e: parquet::errors::ParquetError) -> Self {
        Self::Io(e.to_string())
    }
}

impl From<std::io::Error> for LogError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e.to_string())
    }
}

#[derive(Debug, Default)]
struct Buf {
    f64: Vec<f64>,
    i64: Vec<i64>,
    i32: Vec<i32>,
    bytes: Vec<ByteArray>,
}

#[derive(Debug, Default)]
struct Batch {
    cols: Vec<Buf>,
    rows: usize,
}

/// A Parquet log with a writer thread.
pub struct ParquetLog {
    kinds: Vec<ColKind>,
    all_numeric: bool,
    batch: Batch,
    tx: Option<SyncSender<Batch>>,
    back: Receiver<Batch>,
    thread: Option<JoinHandle<Result<(), LogError>>>,
}

fn new_batch(kinds: &[ColKind], rows: usize) -> Batch {
    Batch {
        cols: kinds
            .iter()
            .map(|k| match k {
                ColKind::F64 => Buf {
                    f64: Vec::with_capacity(rows),
                    ..Buf::default()
                },
                ColKind::I64 => Buf {
                    i64: Vec::with_capacity(rows),
                    ..Buf::default()
                },
                ColKind::I32 => Buf {
                    i32: Vec::with_capacity(rows),
                    ..Buf::default()
                },
                ColKind::Utf8 | ColKind::Bytes => Buf {
                    bytes: Vec::with_capacity(rows.min(4096)),
                    ..Buf::default()
                },
            })
            .collect(),
        rows: 0,
    }
}

fn json_string(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

impl ParquetLog {
    /// Creates `path` with `columns` and the key-value `metadata` (an `esim.units` entry
    /// is added from the columns).
    ///
    /// # Errors
    ///
    /// [`LogError::Io`] when the file cannot be created.
    pub fn create(
        path: &Path,
        columns: &[Column],
        metadata: &[(String, String)],
    ) -> Result<Self, LogError> {
        let fields: Vec<Arc<Type>> = columns
            .iter()
            .map(|c| {
                let (pt, lt) = match c.kind {
                    ColKind::F64 => (PhysicalType::DOUBLE, None),
                    ColKind::I64 => (PhysicalType::INT64, None),
                    ColKind::I32 => (PhysicalType::INT32, None),
                    ColKind::Utf8 => (PhysicalType::BYTE_ARRAY, Some(LogicalType::String)),
                    ColKind::Bytes => (PhysicalType::BYTE_ARRAY, None),
                };
                Type::primitive_type_builder(&c.name, pt)
                    .with_repetition(Repetition::REQUIRED)
                    .with_logical_type(lt)
                    .build()
                    .map(Arc::new)
            })
            .collect::<Result<_, _>>()?;
        let schema = Arc::new(
            Type::group_type_builder("schema")
                .with_fields(fields)
                .build()?,
        );
        let mut units = String::from("{");
        for (i, c) in columns.iter().enumerate() {
            if i > 0 {
                units.push(',');
            }
            units.push_str(&json_string(&c.name));
            units.push(':');
            units.push_str(&json_string(&c.unit));
        }
        units.push('}');
        let mut kv: Vec<KeyValue> = metadata
            .iter()
            .map(|(k, v)| KeyValue::new(k.clone(), v.clone()))
            .collect();
        kv.push(KeyValue::new("esim.units".to_string(), units));
        let props = WriterProperties::builder()
            .set_writer_version(WriterVersion::PARQUET_1_0)
            .set_created_by(format!("esim {}", env!("CARGO_PKG_VERSION")))
            .set_compression(Compression::ZSTD(ZstdLevel::try_new(3)?))
            .set_dictionary_enabled(false)
            .set_encoding(Encoding::PLAIN)
            .set_statistics_enabled(EnabledStatistics::None)
            .set_max_row_group_row_count(Some(ROW_GROUP_ROWS))
            .set_key_value_metadata(Some(kv))
            .build();
        let file = File::create(path)?;
        let mut writer = SerializedFileWriter::new(file, schema, Arc::new(props))?;
        let kinds: Vec<ColKind> = columns.iter().map(|c| c.kind).collect();
        let (tx, rx) = sync_channel::<Batch>(2);
        let (back_tx, back) = sync_channel::<Batch>(4);
        let thread = std::thread::spawn(move || -> Result<(), LogError> {
            while let Ok(mut b) = rx.recv() {
                if b.rows > 0 {
                    let mut rg = writer.next_row_group()?;
                    let mut i = 0;
                    while let Some(mut col) = rg.next_column()? {
                        let buf = &b.cols[i];
                        match col.untyped() {
                            ColumnWriter::DoubleColumnWriter(w) => {
                                w.write_batch(&buf.f64, None, None)?;
                            }
                            ColumnWriter::Int64ColumnWriter(w) => {
                                w.write_batch(&buf.i64, None, None)?;
                            }
                            ColumnWriter::Int32ColumnWriter(w) => {
                                w.write_batch(&buf.i32, None, None)?;
                            }
                            ColumnWriter::ByteArrayColumnWriter(w) => {
                                w.write_batch(&buf.bytes, None, None)?;
                            }
                            _ => return Err(LogError::Io("unsupported column type".into())),
                        }
                        col.close()?;
                        i += 1;
                    }
                    rg.close()?;
                }
                for c in &mut b.cols {
                    c.f64.clear();
                    c.i64.clear();
                    c.i32.clear();
                    c.bytes.clear();
                }
                b.rows = 0;
                let _ = back_tx.try_send(b);
            }
            writer.close()?;
            Ok(())
        });
        let all_numeric = kinds
            .iter()
            .all(|k| matches!(k, ColKind::F64 | ColKind::I64 | ColKind::I32));
        Ok(Self {
            batch: new_batch(&kinds, ROW_GROUP_ROWS),
            kinds,
            all_numeric,
            tx: Some(tx),
            back,
            thread: Some(thread),
        })
    }

    fn join_writer(&mut self) -> Result<(), LogError> {
        drop(self.tx.take());
        match self.thread.take() {
            Some(t) => t
                .join()
                .map_err(|_| LogError::Io("writer thread panicked".into()))?,
            None => Ok(()),
        }
    }

    fn rotate_if_full(&mut self) -> Result<(), LogError> {
        if self.batch.rows < ROW_GROUP_ROWS {
            return Ok(());
        }
        let next = self
            .back
            .try_recv()
            .unwrap_or_else(|_| new_batch(&self.kinds, ROW_GROUP_ROWS));
        let full = std::mem::replace(&mut self.batch, next);
        let send_ok = match self.tx.as_ref() {
            Some(tx) => tx.send(full).is_ok(),
            None => return Err(LogError::Io("log closed".into())),
        };
        if !send_ok {
            // Propagate the writer thread's actual underlying I/O or Parquet error.
            self.join_writer()?;
            return Err(LogError::Io("writer thread stopped".into()));
        }
        Ok(())
    }

    /// Appends a numeric row (one value per column; integer columns take the value
    /// truncated). No allocation within a row group.
    ///
    /// # Errors
    ///
    /// [`LogError::Row`] for a row of the wrong length or with a non-numeric column;
    /// on error no partial values are written.
    pub fn append_numeric(&mut self, row: &[f64]) -> Result<(), LogError> {
        if row.len() != self.kinds.len() {
            return Err(LogError::Row(format!(
                "{} values for {} columns",
                row.len(),
                self.kinds.len()
            )));
        }
        if !self.all_numeric {
            return Err(LogError::Row("non-numeric column in a numeric row".into()));
        }
        for (i, (&v, k)) in row.iter().zip(&self.kinds).enumerate() {
            let c = &mut self.batch.cols[i];
            match k {
                ColKind::F64 => c.f64.push(v),
                ColKind::I64 => c.i64.push(v as i64),
                ColKind::I32 => c.i32.push(v as i32),
                ColKind::Utf8 | ColKind::Bytes => {}
            }
        }
        self.batch.rows += 1;
        self.rotate_if_full()
    }

    /// Appends a mixed row.
    ///
    /// # Errors
    ///
    /// [`LogError::Row`] when the values do not match the columns; on error no partial
    /// values are written.
    pub fn append(&mut self, row: &[Value<'_>]) -> Result<(), LogError> {
        if row.len() != self.kinds.len() {
            return Err(LogError::Row(format!(
                "{} values for {} columns",
                row.len(),
                self.kinds.len()
            )));
        }
        // Validate every column type before mutating any column buffer so a mismatch
        // never leaves columns with mismatched lengths.
        for (i, (v, k)) in row.iter().zip(&self.kinds).enumerate() {
            let ok = matches!(
                (v, k),
                (Value::F64(_), ColKind::F64)
                    | (Value::I64(_), ColKind::I64)
                    | (Value::I32(_), ColKind::I32)
                    | (Value::Str(_), ColKind::Utf8)
                    | (Value::Bytes(_), ColKind::Bytes)
            );
            if !ok {
                return Err(LogError::Row(format!("column {i}: {v:?} for {k:?}")));
            }
        }
        for (i, (v, k)) in row.iter().zip(&self.kinds).enumerate() {
            let c = &mut self.batch.cols[i];
            match (v, k) {
                (Value::F64(x), ColKind::F64) => c.f64.push(*x),
                (Value::I64(x), ColKind::I64) => c.i64.push(*x),
                (Value::I32(x), ColKind::I32) => c.i32.push(*x),
                (Value::Str(s), ColKind::Utf8) => {
                    c.bytes.push(ByteArray::from(s.as_bytes().to_vec()));
                }
                (Value::Bytes(b), ColKind::Bytes) => c.bytes.push(ByteArray::from(b.to_vec())),
                _ => {}
            }
        }
        self.batch.rows += 1;
        self.rotate_if_full()
    }

    /// Writes the last row group and closes the file.
    ///
    /// # Errors
    ///
    /// [`LogError::Io`] from the writer.
    pub fn finish(mut self) -> Result<(), LogError> {
        let last = std::mem::take(&mut self.batch);
        if let Some(tx) = self.tx.take() {
            let send_err = last.rows > 0 && tx.send(last).is_err();
            drop(tx);
            self.join_writer()?;
            if send_err {
                return Err(LogError::Io("writer thread stopped".into()));
            }
            return Ok(());
        }
        self.join_writer()
    }
}

impl Drop for ParquetLog {
    fn drop(&mut self) {
        let _ = self.join_writer();
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    use parquet::file::reader::{FileReader, SerializedFileReader};

    use super::*;

    fn temp_parquet(tag: &str) -> PathBuf {
        static SEQ: AtomicU64 = AtomicU64::new(0);
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        std::env::temp_dir().join(format!("esim-log-{tag}-{}-{n}.parquet", std::process::id()))
    }

    /// Regression H12.1: column type mismatch at column > 0 leaves zero partial values pushed.
    #[test]
    fn append_and_append_numeric_are_atomic_on_mismatch() -> Result<(), Box<dyn std::error::Error>>
    {
        let path = temp_parquet("atomic");
        let cols = [
            Column::new("x", ColKind::F64, "1"),
            Column::new("label", ColKind::Utf8, ""),
            Column::new("count", ColKind::I64, "1"),
        ];
        let mut log = ParquetLog::create(&path, &cols, &[])?;

        // Column 1 mismatches in `append`: column 0 must NOT receive a dangling value.
        assert!(matches!(
            log.append(&[Value::F64(1.0), Value::I64(99), Value::I64(1)]),
            Err(LogError::Row(_))
        ));
        assert_eq!(log.batch.rows, 0);
        assert!(log.batch.cols[0].f64.is_empty());
        assert!(log.batch.cols[1].bytes.is_empty());
        assert!(log.batch.cols[2].i64.is_empty());

        // `append_numeric` on a schema with a Utf8 column must reject before pushing column 0.
        assert!(matches!(
            log.append_numeric(&[2.0, 3.0, 4.0]),
            Err(LogError::Row(_))
        ));
        assert_eq!(log.batch.rows, 0);
        assert!(log.batch.cols[0].f64.is_empty());

        // Subsequent valid rows produce a clean, readable Parquet file.
        log.append(&[Value::F64(10.5), Value::Str("ok"), Value::I64(7)])?;
        log.append(&[Value::F64(20.5), Value::Str("good"), Value::I64(8)])?;
        log.finish()?;

        let file = File::open(&path)?;
        let reader = SerializedFileReader::new(file)?;
        assert_eq!(reader.metadata().file_metadata().num_rows(), 2);
        let _ = std::fs::remove_file(&path);
        Ok(())
    }

    /// Regression H12.2: when the background writer thread returns an I/O error, the real
    /// underlying error is propagated rather than a generic "writer thread stopped".
    #[test]
    fn propagates_real_writer_error_on_send_failure() -> Result<(), Box<dyn std::error::Error>> {
        let path = temp_parquet("errprop");
        let cols = [Column::new("x", ColKind::F64, "1")];
        let mut log = ParquetLog::create(&path, &cols, &[])?;
        // Replace the writer thread with one that exits immediately with a specific error
        // to simulate a disk-full failure before the next send/finish.
        let _ = log.join_writer();
        let (tx, rx) = sync_channel::<Batch>(1);
        drop(rx);
        log.tx = Some(tx);
        log.thread = Some(std::thread::spawn(|| {
            Err(LogError::Io("simulated ENOSPC disk full".into()))
        }));
        log.append_numeric(&[1.0])?;
        let res = log.finish();
        assert!(
            matches!(&res, Err(LogError::Io(msg)) if msg.contains("simulated ENOSPC disk full")),
            "unexpected result: {res:?}"
        );
        let _ = std::fs::remove_file(&path);
        Ok(())
    }

    /// Regression H12.3: dropping `ParquetLog` without calling `finish()` joins the writer
    /// thread cleanly and does not leak a detached thread.
    #[test]
    fn drop_joins_writer_thread_cleanly() -> Result<(), Box<dyn std::error::Error>> {
        let path = temp_parquet("drop");
        let cols = [Column::new("x", ColKind::F64, "1")];
        {
            let mut log = ParquetLog::create(&path, &cols, &[])?;
            log.append_numeric(&[1.0])?;
            log.append_numeric(&[2.0])?;
            // Dropped without calling finish(): Drop closes channel and joins writer thread.
        }
        assert!(path.exists());
        let _ = std::fs::remove_file(&path);
        Ok(())
    }
}
