"""Canonical 119-language catalog and system-prompt mapping for Qwen3-VL."""

DEFAULT_LANGUAGE = 'Chinese - Traditional Chinese'

# Mapping from canonical English catalog key to (Traditional Chinese label, System prompt target).
# Ordered matching docs/real/qwen3vl-supported-languages.md (#1-#119).
SUPPORTED_LANGUAGES: dict[str, tuple[str, str]] = {
    'English': ('英語', 'English'),
    'French': ('法語', 'French'),
    'Portuguese': ('葡萄牙語', 'Portuguese'),
    'German': ('德語', 'German'),
    'Romanian': ('羅馬尼亞語', 'Romanian'),
    'Swedish': ('瑞典語', 'Swedish'),
    'Danish': ('丹麥語', 'Danish'),
    'Bulgarian': ('保加利亞語', 'Bulgarian'),
    'Russian': ('俄語', 'Russian'),
    'Czech': ('捷克語', 'Czech'),
    'Greek': ('希臘語', 'Greek'),
    'Ukrainian': ('烏克蘭語', 'Ukrainian'),
    'Spanish': ('西班牙語', 'Spanish'),
    'Dutch': ('荷蘭語', 'Dutch'),
    'Slovak': ('斯洛伐克語', 'Slovak'),
    'Croatian': ('克羅埃西亞語', 'Croatian'),
    'Polish': ('波蘭語', 'Polish'),
    'Lithuanian': ('立陶宛語', 'Lithuanian'),
    'Norwegian Bokmål': ('書面挪威語', 'Norwegian Bokmål'),
    'Norwegian Nynorsk': ('新挪威語', 'Norwegian Nynorsk'),
    'Persian': ('波斯語', 'Persian'),
    'Slovenian': ('斯洛維尼亞語', 'Slovenian'),
    'Gujarati': ('古吉拉特語', 'Gujarati'),
    'Latvian': ('拉脫維亞語', 'Latvian'),
    'Italian': ('義大利語', 'Italian'),
    'Occitan': ('奧克語', 'Occitan'),
    'Nepali': ('尼泊爾語', 'Nepali'),
    'Marathi': ('馬拉地語', 'Marathi'),
    'Belarusian': ('白俄羅斯語', 'Belarusian'),
    'Serbian': ('塞爾維亞語', 'Serbian'),
    'Luxembourgish': ('盧森堡語', 'Luxembourgish'),
    'Venetian': ('威尼斯語', 'Venetian'),
    'Assamese': ('阿薩姆語', 'Assamese'),
    'Welsh': ('威爾斯語', 'Welsh'),
    'Silesian': ('西里西亞語', 'Silesian'),
    'Asturian': ('阿斯圖里亞斯語', 'Asturian'),
    'Chhattisgarhi': ('恰蒂斯加爾語', 'Chhattisgarhi'),
    'Awadhi': ('阿瓦德語', 'Awadhi'),
    'Maithili': ('邁蒂利語', 'Maithili'),
    'Bhojpuri': ('博杰普爾語', 'Bhojpuri'),
    'Sindhi': ('信德語', 'Sindhi'),
    'Irish': ('愛爾蘭語', 'Irish'),
    'Faroese': ('法羅語', 'Faroese'),
    'Hindi': ('印地語', 'Hindi'),
    'Punjabi': ('旁遮普語', 'Punjabi'),
    'Bengali': ('孟加拉語', 'Bengali'),
    'Oriya': ('奧里亞語', 'Oriya'),
    'Tajik': ('塔吉克語', 'Tajik'),
    'Eastern Yiddish': ('東意第緒語', 'Eastern Yiddish'),
    'Lombard': ('倫巴底語', 'Lombard'),
    'Ligurian': ('利古里亞語', 'Ligurian'),
    'Sicilian': ('西西里語', 'Sicilian'),
    'Friulian': ('弗留利語', 'Friulian'),
    'Sardinian': ('薩丁尼亞語', 'Sardinian'),
    'Galician': ('加利西亞語', 'Galician'),
    'Catalan': ('加泰隆尼亞語', 'Catalan'),
    'Icelandic': ('冰島語', 'Icelandic'),
    'Tosk Albanian': ('托斯克阿爾巴尼亞語', 'Tosk Albanian'),
    'Limburgish': ('林堡語', 'Limburgish'),
    'Dari': ('達里語', 'Dari'),
    'Afrikaans': ('南非荷蘭語', 'Afrikaans'),
    'Macedonian': ('馬其頓語', 'Macedonian'),
    'Sinhala': ('僧伽羅語', 'Sinhala'),
    'Urdu': ('烏爾都語', 'Urdu'),
    'Magahi': ('摩揭陀語', 'Magahi'),
    'Bosnian': ('波士尼亞語', 'Bosnian'),
    'Armenian': ('亞美尼亞語', 'Armenian'),
    'Chinese - Simplified Chinese': ('簡體中文', 'Simplified Chinese'),
    'Chinese - Traditional Chinese': ('繁體中文', 'Traditional Chinese'),
    'Chinese - Cantonese': ('粵語', 'Cantonese'),
    'Burmese': ('緬甸語', 'Burmese'),
    'Arabic - Standard': ('現代標準阿拉伯語', 'Standard Arabic'),
    'Arabic - Najdi': ('納季德阿拉伯語', 'Najdi Arabic'),
    'Arabic - Levantine': ('黎凡特阿拉伯語', 'Levantine Arabic'),
    'Arabic - Egyptian': ('埃及阿拉伯語', 'Egyptian Arabic'),
    'Arabic - Moroccan': ('摩洛哥阿拉伯語', 'Moroccan Arabic'),
    'Arabic - Mesopotamian': ('美索不達米亞阿拉伯語', 'Mesopotamian Arabic'),
    "Arabic - Ta'izzi-Adeni": ('塔伊茲-亞丁阿拉伯語', "Ta'izzi-Adeni Arabic"),
    'Arabic - Tunisian': ('突尼西亞阿拉伯語', 'Tunisian Arabic'),
    'Hebrew': ('希伯來語', 'Hebrew'),
    'Maltese': ('馬爾他語', 'Maltese'),
    'Indonesian': ('印尼語', 'Indonesian'),
    'Malay': ('馬來語', 'Malay'),
    'Tagalog': ('他加祿語', 'Tagalog'),
    'Cebuano': ('宿霧語', 'Cebuano'),
    'Javanese': ('爪哇語', 'Javanese'),
    'Sundanese': ('巽他語', 'Sundanese'),
    'Minangkabau': ('米南佳保語', 'Minangkabau'),
    'Balinese': ('峇里語', 'Balinese'),
    'Banjar': ('班查語', 'Banjar'),
    'Pangasinan': ('邦阿西楠語', 'Pangasinan'),
    'Iloko': ('伊洛卡諾語', 'Iloko'),
    'Waray (Philippines)': ('瓦瑞語', 'Waray (Philippines)'),
    'Tamil': ('坦米爾語', 'Tamil'),
    'Telugu': ('泰盧固語', 'Telugu'),
    'Kannada': ('卡納達語', 'Kannada'),
    'Malayalam': ('馬拉雅拉姆語', 'Malayalam'),
    'Turkish': ('土耳其語', 'Turkish'),
    'North Azerbaijani': ('北亞塞拜然語', 'North Azerbaijani'),
    'Northern Uzbek': ('北烏茲別克語', 'Northern Uzbek'),
    'Kazakh': ('哈薩克語', 'Kazakh'),
    'Bashkir': ('巴什基爾語', 'Bashkir'),
    'Tatar': ('韃靼語', 'Tatar'),
    'Thai': ('泰語', 'Thai'),
    'Lao': ('寮語', 'Lao'),
    'Finnish': ('芬蘭語', 'Finnish'),
    'Estonian': ('愛沙尼亞語', 'Estonian'),
    'Hungarian': ('匈牙利語', 'Hungarian'),
    'Vietnamese': ('越南語', 'Vietnamese'),
    'Khmer': ('高棉語', 'Khmer'),
    'Japanese': ('日語', 'Japanese'),
    'Korean': ('韓語', 'Korean'),
    'Georgian': ('喬治亞語', 'Georgian'),
    'Basque': ('巴斯克語', 'Basque'),
    'Haitian': ('海地克里奧爾語', 'Haitian'),
    'Papiamento': ('帕皮阿門托語', 'Papiamento'),
    'Kabuverdianu': ('維德角克里奧爾語', 'Kabuverdianu'),
    'Tok Pisin': ('巴布亞皮欽語', 'Tok Pisin'),
    'Swahili': ('史瓦希里語', 'Swahili'),
}

_DROPDOWN_CHOICES: list[tuple[str, str]] = [
    (f'{key}（{SUPPORTED_LANGUAGES[key][0]}）', key)
    for key in sorted(SUPPORTED_LANGUAGES)
]


def is_supported_language(language_key: str) -> bool:
    """Return True if language_key is in the canonical 119-language catalog."""
    return isinstance(language_key, str) and language_key in SUPPORTED_LANGUAGES


def validate_language(language_key: str) -> str:
    """Validate language_key against the canonical catalog or raise ValueError."""
    if not is_supported_language(language_key):
        raise ValueError(f'Unsupported language key: {language_key!r}')
    return language_key


def get_dropdown_choices() -> list[tuple[str, str]]:
    """Return all 119 (display_label, catalog_key) pairs sorted alphabetically."""
    return list(_DROPDOWN_CHOICES)


def to_system_prompt_target(language_key: str) -> str:
    """Convert a canonical language catalog key to natural English target wording."""
    validate_language(language_key)
    return SUPPORTED_LANGUAGES[language_key][1]


def build_system_prompt(language_key: str) -> str:
    """Build the system instruction forcing the target response language."""
    target = to_system_prompt_target(language_key)
    return f'Always respond in {target}.'
