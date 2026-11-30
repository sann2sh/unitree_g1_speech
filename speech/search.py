"""Generic local JSON RAG search engine for robot assistant profiles."""

from __future__ import annotations

import glob
import json
import os


class DirectorySearchEngine:
    """Indexes all ``*.json`` record arrays inside a profile directory and
    supports case-insensitive token-conjunction search across flattened
    JSON documents (compatible with both Latin and Unicode scripts).
    """

    def __init__(self, profile_path: str):
        self.profile_path = profile_path
        self.data: dict[str, list] = {}
        if os.path.isdir(profile_path):
            for path in sorted(glob.glob(os.path.join(profile_path, "*.json"))):
                category = os.path.splitext(os.path.basename(path))[0]
                records = self._load_json(path)
                if isinstance(records, list):
                    self.data[category] = records

    @property
    def has_records(self) -> bool:
        return any(bool(items) for items in self.data.values())

    def _load_json(self, path: str):
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return []

    def search(self, query: str, category: str = "all", limit: int = 3) -> str:
        query = query.lower().strip()
        tokens = query.split()
        if not tokens:
            return "Empty search query."

        categories_to_search = (
            [category] if category in self.data else list(self.data.keys())
        )

        results = []
        for cat in categories_to_search:
            for item in self.data[cat]:
                item_str = json.dumps(item, ensure_ascii=False).lower()
                if all(token in item_str for token in tokens):
                    results.append((cat, item))

        if not results:
            return f"No matching records found for query: {query}"

        formatted = [
            f"--- {cat.upper()} MATCH ---\n{json.dumps(item, ensure_ascii=False, indent=2)}"
            for cat, item in results[:limit]
        ]
        summary = f"Found {len(results)} matches. Showing top {len(formatted)}:\n\n"
        return summary + "\n\n".join(formatted)

