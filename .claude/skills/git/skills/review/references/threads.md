# Threads and line comments

`gh api` and its flags follow the [manual](https://cli.github.com/manual/gh_api). The endpoints, the GraphQL query
and the JSON fields below belong to GitHub's API and are **unverified**. Check them against the
[REST](https://docs.github.com/en/rest/pulls) or [GraphQL](https://docs.github.com/en/graphql) reference when one
fails.

## List unresolved threads

```bash
gh api graphql --paginate -F owner='{owner}' -F name='{repo}' -F pr=<n> -f query='
query($owner: String!, $name: String!, $pr: Int!, $endCursor: String) {
  repository(owner: $owner, name: $name) {
    pullRequest(number: $pr) {
      reviewThreads(first: 50, after: $endCursor) {
        pageInfo { hasNextPage endCursor }
        nodes {
          isResolved isOutdated path line
          comments(first: 20) { nodes { databaseId author { login } body } }
        }
      }
    }
  }
}'
```

Keep the nodes with `isResolved: false`. Review summaries and general comments come from
`gh pr view <n> --comments`.

## Post, after a yes

Keep body and JSON files outside the repository. Reply in a thread, using the `databaseId` of its first comment:

```bash
gh api 'repos/{owner}/{repo}/pulls/<n>/comments/<id>/replies' -F body=@<file>
```

Post a summary with line comments as one review:

```bash
gh api 'repos/{owner}/{repo}/pulls/<n>/reviews' --input <review.json>
```

```json
{
  "event": "COMMENT",
  "body": "<summary>",
  "comments": [{"path": "<file>", "line": 12, "side": "RIGHT", "body": "blocker: ..."}]
}
```

`event` is `COMMENT` or `REQUEST_CHANGES`. Approval is the person's own click. A summary alone:
`gh pr review <n> --comment --body-file <file>`.
