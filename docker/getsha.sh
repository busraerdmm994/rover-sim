# Kaynak: source ~/.getsha.sh
# getsha <url> <commit-sha> <dizin> — yalnız o commit'i --depth 1 ile indirir, tam geçmişi çekmez.
getsha() {
  local url="$1" sha="$2" dir="$3"
  git init -q "$dir" \
    && git -C "$dir" remote add origin "$url" \
    && git -C "$dir" fetch -q --depth 1 origin "$sha" \
    && git -C "$dir" checkout -q FETCH_HEAD
}
