## 概要
omuct-robotclub/omuraisu-libraryのno_std Rust向けポーティング。
基本思想はomuraisu-libraryを継承する。
ライブラリとして公開する。
`embassy`等、外部クレートに依存せず、環境に関わらず使用できるAPIを基本とする。
必要に応じてクレート依存するヘルパーを追加し、featuresから選択可能な形とする。

## コマンド
- エラー確認: `cargo check`
- lint: `cargo clippy`
- ビルド: `cargo build`

## 規約
ランタイム依存は最小限に留める。

## テスト
`src/tests/**/*.rs`に記述


