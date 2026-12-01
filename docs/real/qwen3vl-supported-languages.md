# Qwen3-VL Supported Languages

Canonical catalog of the **119** output languages supported by Qwen3-VL in this project.

## Prompt & Language Rules

- **Task prompt stays in English**: the user-editable prompt describes the visual task in English.
- **Output language via system prompt**: the node prepends a system message `Always respond in <System Prompt Target>.` using the natural-English mapping defined below.
- **Default language**: `Chinese - Traditional Chinese` (`Chinese - Traditional Chinese（繁體中文）`).
- **Gradio dropdown behavior**:
  - Options are formatted as `<Catalog Key>（<繁體中文名稱>）` and sorted **alphabetically by `Catalog Key`**.
  - Users can type to filter by English prefix/substring (e.g., typing `F` narrows to languages starting with `F`) or by Traditional Chinese characters.
- **ROS message storage**: `qwen3vl_interfaces/msg/InferenceResult.language` and the ROS `language` parameter always store the exact `Catalog Key`.
- **Natural-English conversion rules**:
  - `Chinese - Simplified Chinese` → `Simplified Chinese`
  - `Chinese - Traditional Chinese` → `Traditional Chinese`
  - `Chinese - Cantonese` → `Cantonese`
  - `Arabic - <Variant>` → `<Variant> Arabic` (`Standard`, `Najdi`, `Levantine`, `Egyptian`, `Moroccan`, `Mesopotamian`, `Ta'izzi-Adeni`, `Tunisian`)
  - All other entries without ` - ` → `Catalog Key` verbatim (including `Waray (Philippines)`).

## Complete 119-Language Catalog

| # | Catalog Key | 繁體中文名稱 | Dropdown Display | System Prompt Target |
| --- | --- | --- | --- | --- |
| 1 | English | 英語 | English（英語） | English |
| 2 | French | 法語 | French（法語） | French |
| 3 | Portuguese | 葡萄牙語 | Portuguese（葡萄牙語） | Portuguese |
| 4 | German | 德語 | German（德語） | German |
| 5 | Romanian | 羅馬尼亞語 | Romanian（羅馬尼亞語） | Romanian |
| 6 | Swedish | 瑞典語 | Swedish（瑞典語） | Swedish |
| 7 | Danish | 丹麥語 | Danish（丹麥語） | Danish |
| 8 | Bulgarian | 保加利亞語 | Bulgarian（保加利亞語） | Bulgarian |
| 9 | Russian | 俄語 | Russian（俄語） | Russian |
| 10 | Czech | 捷克語 | Czech（捷克語） | Czech |
| 11 | Greek | 希臘語 | Greek（希臘語） | Greek |
| 12 | Ukrainian | 烏克蘭語 | Ukrainian（烏克蘭語） | Ukrainian |
| 13 | Spanish | 西班牙語 | Spanish（西班牙語） | Spanish |
| 14 | Dutch | 荷蘭語 | Dutch（荷蘭語） | Dutch |
| 15 | Slovak | 斯洛伐克語 | Slovak（斯洛伐克語） | Slovak |
| 16 | Croatian | 克羅埃西亞語 | Croatian（克羅埃西亞語） | Croatian |
| 17 | Polish | 波蘭語 | Polish（波蘭語） | Polish |
| 18 | Lithuanian | 立陶宛語 | Lithuanian（立陶宛語） | Lithuanian |
| 19 | Norwegian Bokmål | 書面挪威語 | Norwegian Bokmål（書面挪威語） | Norwegian Bokmål |
| 20 | Norwegian Nynorsk | 新挪威語 | Norwegian Nynorsk（新挪威語） | Norwegian Nynorsk |
| 21 | Persian | 波斯語 | Persian（波斯語） | Persian |
| 22 | Slovenian | 斯洛維尼亞語 | Slovenian（斯洛維尼亞語） | Slovenian |
| 23 | Gujarati | 古吉拉特語 | Gujarati（古吉拉特語） | Gujarati |
| 24 | Latvian | 拉脫維亞語 | Latvian（拉脫維亞語） | Latvian |
| 25 | Italian | 義大利語 | Italian（義大利語） | Italian |
| 26 | Occitan | 奧克語 | Occitan（奧克語） | Occitan |
| 27 | Nepali | 尼泊爾語 | Nepali（尼泊爾語） | Nepali |
| 28 | Marathi | 馬拉地語 | Marathi（馬拉地語） | Marathi |
| 29 | Belarusian | 白俄羅斯語 | Belarusian（白俄羅斯語） | Belarusian |
| 30 | Serbian | 塞爾維亞語 | Serbian（塞爾維亞語） | Serbian |
| 31 | Luxembourgish | 盧森堡語 | Luxembourgish（盧森堡語） | Luxembourgish |
| 32 | Venetian | 威尼斯語 | Venetian（威尼斯語） | Venetian |
| 33 | Assamese | 阿薩姆語 | Assamese（阿薩姆語） | Assamese |
| 34 | Welsh | 威爾斯語 | Welsh（威爾斯語） | Welsh |
| 35 | Silesian | 西里西亞語 | Silesian（西里西亞語） | Silesian |
| 36 | Asturian | 阿斯圖里亞斯語 | Asturian（阿斯圖里亞斯語） | Asturian |
| 37 | Chhattisgarhi | 恰蒂斯加爾語 | Chhattisgarhi（恰蒂斯加爾語） | Chhattisgarhi |
| 38 | Awadhi | 阿瓦德語 | Awadhi（阿瓦德語） | Awadhi |
| 39 | Maithili | 邁蒂利語 | Maithili（邁蒂利語） | Maithili |
| 40 | Bhojpuri | 博杰普爾語 | Bhojpuri（博杰普爾語） | Bhojpuri |
| 41 | Sindhi | 信德語 | Sindhi（信德語） | Sindhi |
| 42 | Irish | 愛爾蘭語 | Irish（愛爾蘭語） | Irish |
| 43 | Faroese | 法羅語 | Faroese（法羅語） | Faroese |
| 44 | Hindi | 印地語 | Hindi（印地語） | Hindi |
| 45 | Punjabi | 旁遮普語 | Punjabi（旁遮普語） | Punjabi |
| 46 | Bengali | 孟加拉語 | Bengali（孟加拉語） | Bengali |
| 47 | Oriya | 奧里亞語 | Oriya（奧里亞語） | Oriya |
| 48 | Tajik | 塔吉克語 | Tajik（塔吉克語） | Tajik |
| 49 | Eastern Yiddish | 東意第緒語 | Eastern Yiddish（東意第緒語） | Eastern Yiddish |
| 50 | Lombard | 倫巴底語 | Lombard（倫巴底語） | Lombard |
| 51 | Ligurian | 利古里亞語 | Ligurian（利古里亞語） | Ligurian |
| 52 | Sicilian | 西西里語 | Sicilian（西西里語） | Sicilian |
| 53 | Friulian | 弗留利語 | Friulian（弗留利語） | Friulian |
| 54 | Sardinian | 薩丁尼亞語 | Sardinian（薩丁尼亞語） | Sardinian |
| 55 | Galician | 加利西亞語 | Galician（加利西亞語） | Galician |
| 56 | Catalan | 加泰隆尼亞語 | Catalan（加泰隆尼亞語） | Catalan |
| 57 | Icelandic | 冰島語 | Icelandic（冰島語） | Icelandic |
| 58 | Tosk Albanian | 托斯克阿爾巴尼亞語 | Tosk Albanian（托斯克阿爾巴尼亞語） | Tosk Albanian |
| 59 | Limburgish | 林堡語 | Limburgish（林堡語） | Limburgish |
| 60 | Dari | 達里語 | Dari（達里語） | Dari |
| 61 | Afrikaans | 南非荷蘭語 | Afrikaans（南非荷蘭語） | Afrikaans |
| 62 | Macedonian | 馬其頓語 | Macedonian（馬其頓語） | Macedonian |
| 63 | Sinhala | 僧伽羅語 | Sinhala（僧伽羅語） | Sinhala |
| 64 | Urdu | 烏爾都語 | Urdu（烏爾都語） | Urdu |
| 65 | Magahi | 摩揭陀語 | Magahi（摩揭陀語） | Magahi |
| 66 | Bosnian | 波士尼亞語 | Bosnian（波士尼亞語） | Bosnian |
| 67 | Armenian | 亞美尼亞語 | Armenian（亞美尼亞語） | Armenian |
| 68 | Chinese - Simplified Chinese | 簡體中文 | Chinese - Simplified Chinese（簡體中文） | Simplified Chinese |
| 69 | Chinese - Traditional Chinese | 繁體中文 | Chinese - Traditional Chinese（繁體中文） | Traditional Chinese |
| 70 | Chinese - Cantonese | 粵語 | Chinese - Cantonese（粵語） | Cantonese |
| 71 | Burmese | 緬甸語 | Burmese（緬甸語） | Burmese |
| 72 | Arabic - Standard | 現代標準阿拉伯語 | Arabic - Standard（現代標準阿拉伯語） | Standard Arabic |
| 73 | Arabic - Najdi | 納季德阿拉伯語 | Arabic - Najdi（納季德阿拉伯語） | Najdi Arabic |
| 74 | Arabic - Levantine | 黎凡特阿拉伯語 | Arabic - Levantine（黎凡特阿拉伯語） | Levantine Arabic |
| 75 | Arabic - Egyptian | 埃及阿拉伯語 | Arabic - Egyptian（埃及阿拉伯語） | Egyptian Arabic |
| 76 | Arabic - Moroccan | 摩洛哥阿拉伯語 | Arabic - Moroccan（摩洛哥阿拉伯語） | Moroccan Arabic |
| 77 | Arabic - Mesopotamian | 美索不達米亞阿拉伯語 | Arabic - Mesopotamian（美索不達米亞阿拉伯語） | Mesopotamian Arabic |
| 78 | Arabic - Ta'izzi-Adeni | 塔伊茲-亞丁阿拉伯語 | Arabic - Ta'izzi-Adeni（塔伊茲-亞丁阿拉伯語） | Ta'izzi-Adeni Arabic |
| 79 | Arabic - Tunisian | 突尼西亞阿拉伯語 | Arabic - Tunisian（突尼西亞阿拉伯語） | Tunisian Arabic |
| 80 | Hebrew | 希伯來語 | Hebrew（希伯來語） | Hebrew |
| 81 | Maltese | 馬爾他語 | Maltese（馬爾他語） | Maltese |
| 82 | Indonesian | 印尼語 | Indonesian（印尼語） | Indonesian |
| 83 | Malay | 馬來語 | Malay（馬來語） | Malay |
| 84 | Tagalog | 他加祿語 | Tagalog（他加祿語） | Tagalog |
| 85 | Cebuano | 宿霧語 | Cebuano（宿霧語） | Cebuano |
| 86 | Javanese | 爪哇語 | Javanese（爪哇語） | Javanese |
| 87 | Sundanese | 巽他語 | Sundanese（巽他語） | Sundanese |
| 88 | Minangkabau | 米南佳保語 | Minangkabau（米南佳保語） | Minangkabau |
| 89 | Balinese | 峇里語 | Balinese（峇里語） | Balinese |
| 90 | Banjar | 班查語 | Banjar（班查語） | Banjar |
| 91 | Pangasinan | 邦阿西楠語 | Pangasinan（邦阿西楠語） | Pangasinan |
| 92 | Iloko | 伊洛卡諾語 | Iloko（伊洛卡諾語） | Iloko |
| 93 | Waray (Philippines) | 瓦瑞語 | Waray (Philippines)（瓦瑞語） | Waray (Philippines) |
| 94 | Tamil | 坦米爾語 | Tamil（坦米爾語） | Tamil |
| 95 | Telugu | 泰盧固語 | Telugu（泰盧固語） | Telugu |
| 96 | Kannada | 卡納達語 | Kannada（卡納達語） | Kannada |
| 97 | Malayalam | 馬拉雅拉姆語 | Malayalam（馬拉雅拉姆語） | Malayalam |
| 98 | Turkish | 土耳其語 | Turkish（土耳其語） | Turkish |
| 99 | North Azerbaijani | 北亞塞拜然語 | North Azerbaijani（北亞塞拜然語） | North Azerbaijani |
| 100 | Northern Uzbek | 北烏茲別克語 | Northern Uzbek（北烏茲別克語） | Northern Uzbek |
| 101 | Kazakh | 哈薩克語 | Kazakh（哈薩克語） | Kazakh |
| 102 | Bashkir | 巴什基爾語 | Bashkir（巴什基爾語） | Bashkir |
| 103 | Tatar | 韃靼語 | Tatar（韃靼語） | Tatar |
| 104 | Thai | 泰語 | Thai（泰語） | Thai |
| 105 | Lao | 寮語 | Lao（寮語） | Lao |
| 106 | Finnish | 芬蘭語 | Finnish（芬蘭語） | Finnish |
| 107 | Estonian | 愛沙尼亞語 | Estonian（愛沙尼亞語） | Estonian |
| 108 | Hungarian | 匈牙利語 | Hungarian（匈牙利語） | Hungarian |
| 109 | Vietnamese | 越南語 | Vietnamese（越南語） | Vietnamese |
| 110 | Khmer | 高棉語 | Khmer（高棉語） | Khmer |
| 111 | Japanese | 日語 | Japanese（日語） | Japanese |
| 112 | Korean | 韓語 | Korean（韓語） | Korean |
| 113 | Georgian | 喬治亞語 | Georgian（喬治亞語） | Georgian |
| 114 | Basque | 巴斯克語 | Basque（巴斯克語） | Basque |
| 115 | Haitian | 海地克里奧爾語 | Haitian（海地克里奧爾語） | Haitian |
| 116 | Papiamento | 帕皮阿門托語 | Papiamento（帕皮阿門托語） | Papiamento |
| 117 | Kabuverdianu | 維德角克里奧爾語 | Kabuverdianu（維德角克里奧爾語） | Kabuverdianu |
| 118 | Tok Pisin | 巴布亞皮欽語 | Tok Pisin（巴布亞皮欽語） | Tok Pisin |
| 119 | Swahili | 史瓦希里語 | Swahili（史瓦希里語） | Swahili |
