"""Pluggable profile tool declarations and handlers for local JSON directory RAG."""

from __future__ import annotations

import os
import sys

from google.genai import types
from google.genai.types import Type

SPEECH_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
if SPEECH_DIR not in sys.path:
    sys.path.insert(0, SPEECH_DIR)

from search import DirectorySearchEngine


def get_tool_declarations():
    return [
        types.FunctionDeclaration(
            name="search_directory",
            description=(
                "Search the local profile JSON directory for department rooms, lab locations, "
                "operating hours, services, or extensions. Use short, broad keywords."
            ),
            parameters=types.Schema(
                type=Type.OBJECT,
                properties={
                    "query": types.Schema(
                        type=Type.STRING,
                        description="Short search keywords (e.g. 'robotics', 'reception', 'AI')",
                    ),
                },
                required=["query"],
            ),
        )
    ]


def get_tool_handlers(profile_path: str):
    engine = DirectorySearchEngine(profile_path)

    def _search_directory(args: dict) -> str:
        query = str(args.get("query", ""))
        result = engine.search(query)
        print(f"[RAG] search_directory({query!r}) -> {len(result)} chars")
        return result

    return {"search_directory": _search_directory}

